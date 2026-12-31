#ifdef UVM2_HOST
#include <stdio.h>
#include <stdlib.h>
#endif
/*
 * uvm2_draw.c — Vectrex beam control as a recorded VIA command stream.
 *
 * Ported from the multicart's own VectrexHaltCommandWriter, which is the only
 * version of these sequences proven on real hardware.  Where that writer is a
 * C++ class building into a caller-supplied buffer, this is a single
 * module-level stream because our callers are syscalls, not a frame-composing
 * object.
 *
 * The beam is analog: Port A is a DAC feeding the X integrator directly, while
 * Y, Z (intensity) and the zero reference are sampled off that same DAC through
 * a mux + sample/hold on Port B.  Motion is therefore "set the DAC, release
 * /RAMP for N bus cycles" — the distance is the DAC value times the time, which
 * is why `scale` is the dominant per-vector cost and the main throughput lever.
 */

#include "uvm2_bus.h"
#include <limits.h>
#include "uvm2_draw.h"
#include "uvm2_config.h"
#include "uvm2_smp.h"          /* .vsmp samples injected into the list; see smp_inject */
#ifdef UVM2_PIO_STREAM
#include "uvm2_bus_stream.h"   /* vbus_list_*: a frame's list as a single DMA */
#endif
#ifdef UVM2_CMDS_IN_PSRAM
#include "uvm2_psram.h"
#endif

/* HOW MANY COMMANDS FIT IN ONE FRAME. A per-game knob, not a constant.
 *
 * The 8192 came from the multicart and from a count that no longer holds: "a vector is ~8
 * commands and a 50 Hz frame only has room for ~220 vectors". That was true WHILE THE PACER
 * WAS HOLDING IT BACK to 50 Hz. Unlimited (UVM2_HZ=0) the game draws everything it can fit,
 * and asteroids reaches 744 vectors: 8751 commands, of which 559 fell off the edge —
 * measured, stats.dropped.
 *
 * And a cap that is exceeded does NOT look like an error, it looks like an incomplete
 * drawing, which is the symptom of ten other things. Hence the counter's warning: if
 * dropped is not zero, nothing you see on screen is conclusive.
 *
 * It costs 3 bytes per command per buffer (two buffers in dual core), so raising it is not
 * free: 12288 is 36 KB per buffer, 72 KB for the pair. Raise it per game, with the counter
 * in front of you:
 *
 *     make uvm2 UVM2_CMD_CAPACITY=12288      # and check that stats.dropped stays at 0
 */
#ifndef UVM2_CMD_CAPACITY
#define UVM2_CMD_CAPACITY  8192u
#endif

/* One buffer single-core, two when core 1 replays: core 0 fills the buffer for
 * frame n while core 1 is still replaying frame n-1.  Single-core builds keep
 * exactly one, so nothing grows for a target that does not use it.
 *
 * UVM2_NBUF=3 (dual core): THREE, for a game slower than its own list. With UVM2_REPLAY_LAST
 * core 1 redraws list n until n+1 comes; with two buffers the game, done with n+1, wants n's
 * buffer for n+2 and waits for the redraw in progress to end: half a replay on average (MGS,
 * 33 ms lists, 17 ms a frame waited, 2026-11-09). With three, n+2 goes in n-1's. Core 1 still
 * serves every list in order. */
#ifdef UVM2_DUAL_CORE
#  ifndef UVM2_NBUF
#    define UVM2_NBUF 2u
#  endif
#  if UVM2_NBUF < 2 || UVM2_NBUF > 3
#    error "UVM2_NBUF: 2 or 3 with UVM2_DUAL_CORE"
#  endif
#elif defined(UVM2_PITREX) && !defined(UVM2_HOST)
/* One core that draws the lists itself (the PiTrex on the first Zero): two, so that the last
 * list is whole while the next is built and can be drawn again (uvm2_redraw_poll). */
#  define ONE_CORE_DRAWS 1
#  undef UVM2_NBUF
#  define UVM2_NBUF 2u
#else
#  undef UVM2_NBUF
#  define UVM2_NBUF 1u
#endif
/* the per-frame records' slots: as many as buffers, and two single-core (as always) */
#define UVM2_SLOTS ((UVM2_NBUF) > 1u ? (UVM2_NBUF) : 2u)
#define UVM2_SLOT(f) ((uint32_t)(f) % UVM2_SLOTS)
/* THE LIST, IN SRAM OR IN THE EXTERNAL PSRAM.
 *
 * In SRAM the list competes with the game: dkong leaves 3788 bytes free out of the 496 KB,
 * so raising the 8192 cap does not fit (asking for 16384 overflows by 61748). The UVM2's
 * PSRAM is 8 MB and in an SRAM image nobody uses it, so there the cap stops being a memory
 * problem.
 *
 * WHY THE LATENCY IS AFFORDABLE. The list is REPLAYED at the Vectrex bus's pace: one
 * command is one bus cycle, 667 ns. A sequential read through the XIP cache is far below
 * that, so on core 1's side the latency hides completely. Where it can hurt is WRITING it —
 * core 0, flat out and unpaced — and that is not assumed: compare us_exec and the frame
 * period with the knob and without it.
 *
 * It needs no linker script: it is a pointer to a fixed address. The PSRAM is empty in an
 * SRAM image, and this way it does not touch the pico-sdk's memmap.
 */
#if defined(UVM2_CMDS_IN_PSRAM) && defined(UVM2_PSRAM_IMAGE)
#  error "UVM2_CMDS_IN_PSRAM with the image ALREADY in PSRAM: the list would overwrite the code itself"
#endif

#ifdef UVM2_CMDS_IN_PSRAM
/* THROUGH THE UNCACHED ALIAS (0x15000000), NOT THE NORMAL WINDOW (0x11000000).
 *
 * MEASURED, by writing 16 KB and checking it back through the alias: through the cached
 * window 2512 words of 4096 fail; through the alias, ZERO. The PSRAM is healthy — what
 * corrupts the data is going through the XIP cache on the way in, which fills the line by
 * reading from the chip what has not been written yet, mixes it, and hands back the mix.
 *
 * AND IT IS THE SAME TRAP THAT WAS ALREADY WRITTEN DOWN: verifying through the cache says
 * nothing about the chip. That is why the two-stage loader "worked" (12 KB payloads, which
 * fit in the 16 KB of cache), why asteroids from PSRAM "booted but shimmered", and why the
 * command list collapsed the drawing into a diagonal. One fault, not three.
 *
 * Here it is also the right thing by design: the list is written once and read once, so the
 * cache can contribute nothing — only get in the way. */
#  ifndef UVM2_PSRAM_CMDS_BASE
#    define UVM2_PSRAM_CMDS_BASE 0x15000000u
#  endif
typedef uint8_t uvm2_cmd_buf[UVM2_CMD_CAPACITY * 3u];
static uvm2_cmd_buf *const s_cmds = (uvm2_cmd_buf *)(uintptr_t)UVM2_PSRAM_CMDS_BASE;
#else
static uint8_t s_cmds[UVM2_NBUF][UVM2_CMD_CAPACITY * 3u];
#endif
static uint32_t s_count;
/* buffer being filled; always 0 single-core. Frame 1's own (frame n fills buffer n % NBUF, which
 * core 1 reads back by n): it started at 0, and the first list core 1 served was empty */
static uint32_t s_buf = 1u % UVM2_NBUF;

/* The colour table of each list buffer (see uvm2_draw.h). In SRAM even when the list lives
 * in PSRAM: 520 bytes per buffer, and whoever reads it reads it once per list. */
static struct uvm2_color_marks s_colors[UVM2_NBUF];
static uint32_t s_color_now;            /* the colour SET_COLOR left set, 0 = none */
const struct uvm2_color_marks *volatile uvm2_color_exec;
uint32_t uvm2_color_dropped;

/* The table of buffer `b` for the replay, or NULL when nothing in it is coloured. */
static const struct uvm2_color_marks *colors_of(uint32_t b)
{
    return s_colors[b].n ? &s_colors[b] : 0;
}

/* From the next command on, draw in `rgb`. Consecutive changes with no command between them
 * keep only the last one. */
void uvm2_draw_color(uint32_t rgb)
{
    rgb &= 0xFFFFFFu;
    if (rgb == s_color_now) return;
    s_color_now = rgb;
    struct uvm2_color_marks *c = &s_colors[s_buf];
    if (c->n && c->m[c->n - 1u].cmd == s_count) {
        /* Changed again before any command: the entry takes the new colour, and goes if that is
         * the colour already in effect before it (a caller that sets two colours a stroke). */
        const uint32_t before = c->n >= 2u ? c->m[c->n - 2u].rgb : 0u;
        if (rgb == before) c->n--; else c->m[c->n - 1u].rgb = rgb;
        return;
    }
    if (c->n >= UVM2_COLOR_MARKS) { uvm2_color_dropped++; return; }
    c->m[c->n].cmd = s_count;
    c->m[c->n].rgb = rgb;
    c->n++;
}

/* OUTSIDE THE #ifdef UVM2_DUAL_CORE: it is used by UNCONDITIONAL code.
 *
 * These used to be inside, next to `s_len[2]`, and with that EVERY single-core target
 * stopped compiling. An `#ifdef` is not only an option: it is the boundary of what exists,
 * and putting a variable used outside it in there breaks builds nobody looks at daily. */
static volatile uint32_t s_cycles_pub[UVM2_SLOTS];
/* The bounding box of the frame being built, in device units. */
static int32_t s_box_x0 = 32767, s_box_y0 = 32767, s_box_x1 = -32768, s_box_y1 = -32768;
static int32_t s_box_w_prev;
/* Commands in the list RIGHT AFTER opening the frame (the prologue). Anything past that
 * is real content. */
static uint32_t s_count_after_begin;
static uint32_t s_cycles_after_begin;   /* the same, in bus cycles (uvm2_list_clear_frame) */
static uint32_t s_peak_i, s_peak_k, s_peak_n;

#ifdef UVM2_DUAL_CORE
/* The handshake, and the only shared state between the cores besides the
 * buffers themselves.  Both only ever count up, so a 32-bit load can never tear
 * and no lock is needed — ordering comes from the barriers around them. */
volatile uint32_t uvm2_frame_request;   /* frames core 0 has finished building */
volatile uint32_t uvm2_frame_done;      /* frames core 1 has finished replaying */
static volatile uint32_t s_len[UVM2_SLOTS];
static uint32_t s_frame_no = 1;

const uint8_t *uvm2_frame_buffer(uint32_t frame) { return s_cmds[UVM2_SLOT(frame)]; }
uint32_t        uvm2_frame_length(uint32_t frame) { return s_len[UVM2_SLOT(frame)]; }
uint32_t        uvm2_frame_slots(void) { return UVM2_SLOTS; }
/* the colour table of that frame's buffer (s_colors has UVM2_NBUF; a slot past it is buffer 0) */
const struct uvm2_color_marks *uvm2_frame_colors(uint32_t frame)
{
    const uint32_t b = UVM2_SLOT(frame);
    return colors_of(b < UVM2_NBUF ? b : 0u);
}
#endif
static uint32_t s_frames;
/* For uvm2_last_list (single core): the closed frame's length, and whether a frame is open —
 * with one buffer, an open frame is overwriting the closed one from its first command. */
static uint32_t s_last_len;
static int      s_frame_open;

/* Shadow of the VIA state, so a command is only emitted when something really
 * changes.  Data bytes, not the shifted command fields. */
static uint8_t  s_porta = 0x00;
/* Every 8-bit value is a legal DAC setting, so `stale` needs its own flag rather
 * than a sentinel that could collide with a real one. */
static int      s_porta_stale = 1;
static uint8_t  s_portb = UVM2_PB_IDLE;
static uint8_t  s_pcr   = UVM2_PCR_IDLE;
static int s_beam_on = 0;  /* beam state (SR), for the SR dialect's keep-lit */
static int      s_y     = 0;        /* value currently held by the Y S/H  */
static int      s_z     = 0;        /* value currently held by the Z S/H  */
static int      s_pos_x = 0;        /* beam position since the last centre */
/* A curve ends with a re-zero that does NOT leave the beam where the SDK's own does: a straight
 * stroke drawn after it, from the same coordinates, came out displaced -- a second line beside
 * the first, always the same one, not growing with more curves and not cured by waiting 1000
 * cycles; a second full re-zero before the stroke put it back (curvecal on the PiTrex,
 * 2026-12-12; why the first one falls short is OPEN). So the next uvm2_draw_reset after a curve
 * re-zeroes in full instead of taking the beam as already centred. */
static int      s_rezero_owed = 0;
static int      s_pos_y = 0;
/* A re-zero has left the beam at the tube's centre, off the game's stage origin (see
 * uvm2_stage_* further down): the next relative move pays it. */
static int      s_stage_owed = 1;

static uint32_t s_frame_cycles;     /* bus cycles the last frame really took */
/* Ramp cycles for a full-scale delta. 160 puts it at THE CARTRIDGE'S SIZE, checked on
 * screen with dkong on 2026-08-12; with 128 the scenery came out visibly small. And it is
 * CHEAPER than the 128 it replaced: 154 cycles per vector against 157. We had been drawing
 * small and paying more for it.
 *
 * The reason is not that making it bigger is free — distance is speed times time and the
 * DAC is already full: of 992 measured writes the median is 25, the p90 is 89 and 11
 * saturate at 127, so raising the gain would clip the long strokes — it is the fixup floor,
 * which doubles the delta and halves the ramp for as long as the scale stays above
 * UVM2_RAMP_FLOOR:
 *
 *     from 128:  128 -> 64 -> 32          it stops.  Final ramp 32
 *     from 160:  160 -> 80 -> 40 -> 20    one more.  Final ramp 20
 *
 * So this knob moves IN STEPS, not continuously. Measured:
 *     128 -> 157 c/vector    144 -> 147    160 -> 154
 * 144 is the cheapest and draws small; 160 gets the size right. If this ever needs real
 * tuning, the place is RAMP_FLOOR, not this number.
 *
 * IT IS PAID IN BRIGHTNESS: short vectors go from 32 ramp cycles to 20, i.e. less time lit.
 * No degradation was seen in dkong; it is what to look at if a game with fine detail comes
 * out dim. */
static uint32_t s_scale = 160;

/* Timings, in bus cycles.  Named because they are exactly the knobs to turn
 * when the picture is right but the frame is too expensive. */
/* Sample-and-hold settling, AS A FUNCTION OF THE JUMP.
 *
 * The capacitor takes as long as the voltage it has to travel, not as long as the stroke
 * that comes afterwards. And the fixup doubles the delta of short vectors, so a small step
 * ends up asking for a BIG jump — which is why the short ones suffered, the opposite of
 * what you would expect.
 *
 * MEASURED on the console 2026-08-12 with dkong: with 8 fixed the steps sag in Y and the
 * drawing shrinks; with 14 fixed they come out right but the refresh drops from 24.8 to
 * 13.3 fps (138 -> 167 cycles per vector), because it is paid on EVERY mux sample. With 10
 * they come out right "nearly always", which is the signature of a badly placed threshold:
 * some jumps make it and some do not.
 *
 * The physics: Ron(4052) x 10 nF = 1.8 us = 2.7 E cycles per tau. 8 cycles is 3 tau (5%
 * error), 14 is 5.2 tau (0.6%). A small jump can afford 5%; a full-scale one cannot.
 *
 * Linear in the jump between the two extremes. The real law is logarithmic, so this
 * OVERPAYS on medium jumps — and even so it is far cheaper than the fixed maximum. If it
 * needs tuning, this is the place, with the bracket on screen. */
#define UVM2_HOLD_MIN        4u     /* tiny jumps: they ask for no more        */
#define UVM2_HOLD_MAX        15u    /* full scale: 5.5 tau, 1 LSB of error     */
#define UVM2_HOLD_DELAY      UVM2_HOLD_MAX   /* when we do not know where we came from */
/* What value the BRIGHTNESS hold is primed with when the VIA is set up: 0x7F (full scale)
 * in the frame preamble; the other two channels — zero reference and Y — go to zero. A game changes it with -DUVM2_Z_PRIME=N if it
 * measures something else on ITS console. */
#ifndef UVM2_Z_PRIME
#define UVM2_Z_PRIME 0x7F
#endif
#define UVM2_BLANK_OFF_DELAY 3u     /* ramp starts this early, before lighting */
#define UVM2_BLANK_ON_DELAY  16u    /* beam stays lit after the ramp stops     */
#define UVM2_ZERO_BASE       45u    /* centring cost, plus scale/4             */

/* Commands lost in the frame being built, because the list filled up. Dumped into stats in
 * frame_end. Declared here and not below because emit() is what increments it. */
/* Signature of what emit() asks to be written, against what the chip hands back on
 * re-reading it. */
uint32_t uvm2_sig_emitted = 2166136261u, uvm2_sig_reread, uvm2_sig_bad, uvm2_sig_laps;
uint32_t uvm2_sig_copy, uvm2_sig_copy_bad, uvm2_sig_copy_laps;

static uint32_t s_dropped;
static uint32_t s_ramps_clamped;   /* see uvm2_stats.ramps_clamped */

/* THE FRAME CLOSE HAS RESERVED ROOM. If the list fills up half way through the game, what
 * gets thrown away is the TAIL — and the tail is frame_end's close: blanking the beam, the
 * recalibration and the zero clamp. Those went through emit() too and were dropped just the
 * same, so a full frame left the beam LIT wherever it happened to be for the gap between
 * frames and the next one's preamble. On screen: blindingly bright strokes in the HUD
 * (which is drawn last and is the first thing lost) and a half-drawn HUD. Described on
 * 2026-08-31 on the 25m screen with barrels; that same day a frame of exactly 8192 commands
 * was read back, i.e. touching the ceiling.
 *
 * The game may only fill up to UVM2_CMD_RESERVE from the end; frame_end lifts the limit for
 * its close. A truncated frame still ends blanked and clamped. */
#define UVM2_CMD_RESERVE 64u
static uint32_t s_limit = UVM2_CMD_CAPACITY - UVM2_CMD_RESERVE;

/* WHAT THE LIST IS GOING TO COST, in E cycles and while it is being built.
 *
 * It is needed to close the frame at a fixed length (30023 cycles), spending the leftover
 * on commands, not on silence. To know how much is
 * left over you have to know how much has been spent, and nobody was counting that: there
 * was only `bus_cycles`, which is measured AFTER replaying. */
static uint32_t s_cycles;

uint32_t uvm2_list_cycles(void) { return s_cycles; }

/* Commands queued so far in the list being built. Like `uvm2_emit_raw`, this is for
 * measurement benches only: reading it between two calls says how many commands that
 * call cost, which `uvm2_stats.commands` cannot because it is only written when the
 * frame closes. Nothing in a game should need it. */
uint32_t uvm2_list_commands(void) { return s_count; }
/* The list being built (uvm2_list_commands of it so far): a BIOS keeps a copy of a small one
 * built at boot to replay it on its own (the pause sign, uvm2_replay_extra). */
const uint8_t *uvm2_list_buffer(void) { return s_cmds[s_buf]; }
/* The list back to `count` commands and `cycles` (uvm2_list_commands / uvm2_list_cycles read
 * before): what was drawn since is taken out again. The debug monitor builds its pause sign on
 * top of a frame this way, keeps a copy and leaves the frame as it was (uvm2_monitor.c). */
/* THE COLOUR TABLE REWINDS WITH THE LIST. Its entries name commands by number, so the ones for
 * the commands taken out go too; and if the colour still set is not the one in effect at the new
 * end, it is marked there again, so what is drawn next keeps it. */
static void color_rewind(uint32_t count)
{
    struct uvm2_color_marks *c = &s_colors[s_buf];
    while (c->n && c->m[c->n - 1u].cmd >= count) c->n--;
    const uint32_t in_effect = c->n ? c->m[c->n - 1u].rgb : 0u;
    if (in_effect != s_color_now) {
        if (c->n >= UVM2_COLOR_MARKS) { uvm2_color_dropped++; return; }
        c->m[c->n].cmd = count;
        c->m[c->n].rgb = s_color_now;
        c->n++;
    }
}

void uvm2_list_rewind(uint32_t count, uint32_t cycles)
{
    if (count <= s_count) { s_count = count; s_cycles = cycles; color_rewind(count); }
    uvm2_draw_invalidate();
}
/* Everything the game drew in this frame out again, back to where uvm2_frame_begin left the
 * list: the debug monitor's upload screen takes the whole picture (uvm2_monitor.c). */
void uvm2_list_clear_frame(void) { uvm2_list_rewind(s_count_after_begin, s_cycles_after_begin); }
/* How many more commands the game may still put in this frame's list (uvm2_hud.c asks, so it
 * never makes a list overflow). */
uint32_t uvm2_list_room(void) { return s_limit > s_count ? s_limit - s_count : 0u; }

/* Those of the frame already PUBLISHED, which is the one core 1 replays. */
uint32_t uvm2_frame_cycles(uint32_t frame) { return s_cycles_pub[UVM2_SLOT(frame)]; }

/* WHAT ONE COMMAND COSTS AT LEAST, in bus cycles: the board's, and the list's clock has to
 * know it.
 *
 * On the cartridges a write is one E period and a command with no gap costs exactly that. A
 * PiTrex's logic leaves an idle period after every access, so there a command costs two
 * however short its gap (pitrex/uvm2_bus_pitrex.c measures it; pitrex.mk says 2 here). The
 * executor cannot make that up — it used to try, by taking the excess out of the waits that
 * followed, and those waits are the ramp finishing and the sample-and-hold charging — so the
 * frame really is that much longer, and everything that counts by `s_cycles` (the pacer's
 * filler, the audio's clock, the HUD) has to count the same. */
#ifndef UVM2_CMD_MIN_CYCLES
#define UVM2_CMD_MIN_CYCLES 1u
#endif
static inline uint32_t cmd_cycles(uint32_t delay)
{
    const uint32_t c = delay + 1u;   /* the write takes its E period, and the gap follows */
    return c < UVM2_CMD_MIN_CYCLES ? UVM2_CMD_MIN_CYCLES : c;
}

static inline void emit(uint32_t reg, uint32_t data, uint32_t delay)
{
    if (s_count < s_limit) {
        s_cycles += cmd_cycles(delay);
        const uint32_t w = UVM2_CMD(reg, data, delay);
        const uint32_t v = UVM2_CMD_PACK(w);
        uint8_t *d = &s_cmds[s_buf][s_count * 3u];
        d[0] = (uint8_t)v; d[1] = (uint8_t)(v >> 8); d[2] = (uint8_t)(v >> 16);
        s_count++;
#ifdef UVM2_CMDS_IN_PSRAM
        /* WHAT IS ASKED TO BE WRITTEN, signed here — before it goes out to the bus.
         *
         * The psramrw test writes through the uncached alias and gives ZERO failures in
         * 4096 words, but it does so with the machine IN SILENCE: no stream, no DMA and no
         * cartridge bus moving. The game does not. Comparing this signature against the one
         * from re-reading the list off the chip says whether the writes hold UP UNDER LOAD,
         * which is the only remaining difference between the test that passes and the game
         * that collapses. */
        uvm2_sig_emitted ^= d[0]; uvm2_sig_emitted *= 16777619u;
        uvm2_sig_emitted ^= d[1]; uvm2_sig_emitted *= 16777619u;
        uvm2_sig_emitted ^= d[2]; uvm2_sig_emitted *= 16777619u;
#endif
    }
    else                             s_dropped++;   /* NEVER silently: see stats.dropped */
}
/* ONE RAW COMMAND INTO THE LIST. Measurement benches only: a game draws through the
 * geometric API, not through here. It exists because measuring the EXECUTOR needs lists
 * with a known gap, and building those with draw_line means building the beam model on top
 * of them too. */
void uvm2_emit_raw(uint32_t reg, uint32_t data, uint32_t gap)
{
    emit(reg, data, gap);
}


/* ── Primitive register writes ────────────────────────────────────────────── */

extern volatile uint32_t BEAM_VIA_SR;   /* in vectrex-draw; see via_setup */

static void set_porta(uint8_t v, uint32_t delay)
{
    if (s_porta == v && !s_porta_stale) return;
    s_porta = v;
    s_porta_stale = 0;
    emit(UVM2_VIA_PORTA, v, delay);
}

/* Sample the current DAC value into one of the mux channels: disable the mux,
 * select the channel, enable it for `delay` cycles, then park Port B again. */
static void mux_sample(uint8_t channel, uint32_t delay)
{
    uint8_t keep = (uint8_t)(s_portb & 0xF8u);   /* preserve /RAMP + sound bits */
    emit(UVM2_VIA_PORTB, keep | channel | UVM2_PB_MUX_DISABLE, 0);
    emit(UVM2_VIA_PORTB, keep | channel | UVM2_PB_RAMP_OFF,    delay);
    emit(UVM2_VIA_PORTB, s_portb, 0);
}

/* Cycles the hold needs to travel `from` -> `to`.
 *
 * THE LAW IS LOGARITHMIC, not linear: an RC reaches 1 LSB at t = tau * ln(jump), with
 * tau = Ron(4052) x 10 nF = 1.8 us = 2.7 E cycles. Doubling the jump costs one more tau,
 * not twice the time.
 *
 * The first version interpolated linearly and was bad in BOTH directions: it overpaid on
 * small jumps — which are the majority — and came up SHORT on medium ones (a jump of 64
 * needs 11.3 cycles and it gave 9.5). It cost 151 cycles per vector against 138 for the
 * broken minimum and 167 for the fixed maximum.
 *
 * ln(d) = log2(d) * 0.693, and the integer log2 is the position of the highest bit, which
 * the CPU gives in one instruction. tau * ln2 = 1.87 cycles per bit. */
/* EACH CHANNEL ITS OWN TIME, AND THAT IS NOT SYMMETRY: THEY ARE DIFFERENT CAPACITORS.
 *
 * The 4 and the 15 came from a tau computed over C304 (10 nF) and applied to all three
 * channels equally. But THREE holds go through the mux — Y, Z and the zero reference — each
 * with its own capacitor, and PiTrex has four separate times (YSH_A/B, XSH_A/B) precisely
 * because one number does not fit them all.
 *
 * And it is needed HERE, not in the abstract: with the `paths` trio on the console, a stroke
 * that only asks for X comes out SLANTED, i.e. Y moves where the list asks for vy = 0
 * exactly. If Y is not sampled for long enough, the held value stops half way and the error
 * depends on the jump — which is exactly what you see.
 *
 * LIVE knobs, separate per channel, with the long-standing values as defaults: moving the Y
 * one cannot change the brightness, and leaving them alone changes nothing already
 * measured. */
/* uvm2_draw_reset, the SR dialect: 1 = the zero reference's channel is closed BEFORE the DAC
 * moves on (see there). On by default where a write can land a cycle late: the PiTrex.
 * BUT NOT ON THE FIRST PI ZERO: there it broke every letter (strokes bent where a glyph
 * re-zeroes; the menu, built before 9a8e5f3, drew right on the same card). Found on the console
 * 2026-12-18 by bisecting the SDK and then each of 9a8e5f3's two switches: latch_drop 0 still
 * broken, close_first 0 clean. The Zero 2's measurement that chose 1 stands for the Zero 2. */
/* AND NOT ON THE ZERO 2 EITHER (2026-12-22). Its menu's list and the Zero 1's, read over the WiFi
 * on one card, differed only here: the Zero 2 made a third of a DAC step out of 1 then 0 for 3
 * cycles, and its calibration's `zero` went in jumps (each unit 0.13 of a step, through a choice
 * of patterns). With 0 and the same `zero` as the Zero 1 (87), set live, its text came out as
 * straight as the Zero 1's. One way on both boards. */
#ifndef UVM2_ZERO_CLOSE_FIRST
#  define UVM2_ZERO_CLOSE_FIRST 0
#endif
volatile int32_t uvm2_zero_close_first = UVM2_ZERO_CLOSE_FIRST;
/* WHAT THE CAPTURED ORDER LEAVES IN THE REFERENCE, as a DAC value. There the capacitor sits
 * at the offset and then follows the DAC towards 0xFF (-1) for ZERO_REF_EXPOSED cycles (the
 * 0xFF's own delay of 3 and the cycle of the write that closes the channel) through the
 * mux's RC, tau = 2.7 cycles (the note on hold times above): it keeps e^(-4/2.7) = 0.2273
 * of the way, 233/1024. Every calibration on a card (config/uvm2.cfg, `zero`) was found by
 * eye against that: with the channel closed first the DAC is given the value itself.
 * MGS, 2026-12-07: offset 9 -> 1, and the picture back where 9 had it. */
/* ...AND THAT FIGURE WAS WRONG: MEASURED, IT IS 0.133. On the console (2026-12-07), with
 * the calibration program and the menu both built on the fractional reference below: the
 * text is straight at offset 5 under the 0.2273 conversion, which is a reference of +0.33
 * of a step; and the same console's text is straight at offset 9 in the captured order
 * (the calibration program as built in November). So the captured order leaves
 * (9 + 1) * k - 1 = 0.33, k = 0.133: the 0xFF is on the open channel for longer than the
 * 4 cycles counted above (2.7 * ln(1/0.133) = 5.4), as it would be if the write that
 * closes the channel were one of those this board stretches. ONE CONSOLE, ONE VALUE: it
 * makes a card's `zero` mean the same in a program built before this and in one built
 * after, on the console it was measured on. */
#define ZERO_REF_KEPT_Q10 136
static int32_t zero_ref_as_captured(int32_t offset)
{
    return (((offset + 1) * ZERO_REF_KEPT_Q10 + 512) >> 10) - 1;
}
/* ...AND THAT ROUNDING THREW THE CALIBRATION AWAY (the PiTrex's menu, 2026-12-07). The
 * conversion squeezes the card's units by 4.4 and the DAC only has whole steps: offsets 5,
 * 6 and 9 became 0, 1 and 1. On the console the menu's text lines came out tilted, 6 and 9
 * looked the same, and the calibration program (built before this) showed one thing and
 * every other program drew another. A whole DAC step of reference is far too coarse.
 *
 * THE FRACTION IS PUT BACK THE WAY THE CAPTURED ORDER MADE IT, BUT ONE STEP WIDE. The
 * capacitor is settled on one DAC value and then follows the NEXT one for a few cycles
 * before the channel closes: e^(-t/2.7) of the step is left. A write that lands a cycle
 * late still moves it, but by a fraction of ONE step, where the captured order's 0xFF
 * moved it by a fraction of (offset + 1) of them.
 *
 * The exposure is the value's own delay plus the cycle of the write that follows it, and
 * a command on this board costs at least two cycles (uvm2_pitrex_bus.write_cycles): 3 is
 * the shortest. What is left of the step after 3..7 cycles, in 1/1024: */
#define ZERO_REF_STEPS 5
static const uint16_t ZERO_REF_LEFT_Q10[ZERO_REF_STEPS] = { 337, 233, 161, 111, 76 };
#define ZERO_REF_FIRST_EXPOSURE 3
volatile int32_t uvm2_zero_fraction = 1;      /* 0 = the rounded value, as it was on 2026-12-07 */
/* The reference for `offset` as: settle on *settle, then (if *cycles) *then for *cycles. */
/* NOT COPIED INTO ITS CALLER, AND SMALL. At -O3 its two loops were unrolled into uvm2_draw_reset,
 * which went from 1184 to 4260 bytes between v1.4.19 and v1.5.1, and that tipped AAE ports over
 * the UVMC2's SRAM (Cosmic Chasm by 912 bytes). It runs once per re-zero and chooses three numbers:
 * nothing here is worth those bytes in speed. Measured: uvm2_draw_reset 1580 + this 204. */
__attribute__((noinline, optimize("Os")))
static void zero_ref_plan(int32_t offset, int32_t *settle, int32_t *then, int32_t *cycles)
{
    const int32_t q10 = (offset + 1) * ZERO_REF_KEPT_Q10 - 1024;      /* the target, in 1/1024 of a step */
    const int32_t n = q10 >> 10, frac = q10 - n * 1024;               /* n + frac/1024, frac 0..1023 */
    int32_t best = frac <= 1024 - frac ? frac : 1024 - frac;          /* the whole steps: n, or n + 1 */
    *settle = frac <= 1024 - frac ? n : n + 1;
    *then = *settle; *cycles = 0;
    if (!uvm2_zero_fraction) return;
    /* one step wide, or two (twice as exposed to a late write, and only chosen where one
     * step leaves a hole: between 0.34 and 0.66) */
    for (int32_t wide = 1; wide <= 2; wide++) {
        for (int i = 0; i < ZERO_REF_STEPS; i++) {
            const int32_t above = wide * ZERO_REF_LEFT_Q10[i];              /* n + wide, then n */
            const int32_t below = 1024 - above;                             /* n + 1 - wide, then n + 1 */
            const int32_t d_above = frac > above ? frac - above : above - frac;
            const int32_t d_below = frac > below ? frac - below : below - frac;
            /* NEVER UP ACROSS ZERO WITH THE CHANNEL OPEN. Settled on a negative step and then
             * exposed to 0 or more, the whole picture came out bent and moved: offsets 2, 5, 6
             * and 11 on a Zero 2 (2026-12-19), every time, with 4, 7, 8, 9, 14 and 20 clean, and
             * 5 and 11 clean too without the step (uvm2_zero_fraction 0). Down across zero is
             * fine (0, 4, 7 do it). WHY is not known; the next nearest way is taken. */
            const int up_across = n + 1 - wide < 0 && n + 1 >= 0;
            if (d_above < best) { best = d_above; *settle = n + wide;     *then = n;     *cycles = ZERO_REF_FIRST_EXPOSURE + i; }
            if (d_below < best && !up_across) { best = d_below; *settle = n + 1 - wide; *then = n + 1; *cycles = ZERO_REF_FIRST_EXPOSURE + i; }
        }
    }
}
volatile int32_t uvm2_hold_y_min = (int32_t)UVM2_HOLD_MIN;
volatile int32_t uvm2_hold_y_max = (int32_t)UVM2_HOLD_MAX;
volatile int32_t uvm2_hold_z_min = (int32_t)UVM2_HOLD_MIN;
volatile int32_t uvm2_hold_z_max = (int32_t)UVM2_HOLD_MAX;

static uint32_t hold_between(int from, int to, int32_t lo, int32_t hi)
{
    if (lo < 1) lo = 1;
    if (hi < lo) hi = lo;
    uint32_t d = (uint32_t)(to > from ? to - from : from - to);
    if (d == 0) return (uint32_t)lo;
    uint32_t bits = 32u - (uint32_t)__builtin_clz(d);      /* ~log2(d) + 1 */
    int32_t  t    = (int32_t)((bits * 187u) / 100u);       /* tau * ln2    */
    if (t < lo) t = lo;
    if (t > hi) t = hi;
    return (uint32_t)t;
}

/* the usual one, for places that are not a specific channel (the zero clamp) */
static uint32_t hold_for(int from, int to)
{
    return hold_between(from, to, (int32_t)UVM2_HOLD_MIN, (int32_t)UVM2_HOLD_MAX);
}

static void set_y(int y, uint32_t delay)
{
    /* Y IS NEVER CACHED. NEVER.
     *
     * "The S/H still holds it" was an assumption, and it is the kind of assumption this
     * project already pays dearly for: mux channel 0 is C304, a 10 nF capacitor (netlist,
     * see the logic-board notes), and a capacitor DISCHARGES. X does not have that problem
     * because it is the live DAC, with no hold — which is exactly why the measured drift
     * was 7 times larger in Y than in X.
     *
     * And this is not theory: a bus capture of a clean frame opens channel 0 on 100.0% of
     * the ramps (647 of 647), whatever the value. We skipped it on 12 and sat at 98.2%. Z CAN
     * be cached (4 recharges of C306 per frame are enough), so the rule is not "cache
     * nothing": it is do not cache Y. */
    delay = hold_between(s_y, y, uvm2_hold_y_min, uvm2_hold_y_max);
    s_y = y;
    set_porta((uint8_t)y, 0);
    mux_sample(UVM2_MUX_Y, delay);
}

/* THE GAP AFTER SR=00 IS SET BY WHAT COMES NEXT, not by the blanking. Measured in a
 * bus capture: 15 cycles if ORA follows (the brightness batch) and 12 if the clamp's PCR
 * follows. The physical 8 — the SR's 8 shifts — fits in both. We used 12 for both. */
#define UVM2_SR_A_ORA  15u
#define UVM2_SR_A_PCR  12u
static void beam_off_and_wait_h(uint32_t gap);

/* ── THE BRIGHTNESS LIVES IN A CAPACITOR, AND A CACHE DOES NOT KNOW THAT ──────────────
 *
 * Z is not a register on the VIA. It is C306, 10 nF, sampled through the CD4052 and held
 * for an LF347 input (IC303C) — read from the schematic, not remembered: LogicBoard 3GE,
 * mux channel 2. A JFET input leaks, so the charge walks away on its own; nothing about
 * that is visible from here, and `s_z` is a variable that never droops.
 *
 * WHAT THAT COST, reported from the console 2026-09-30: leave the calibration wizard up and
 * the picture FADES, over minutes, until it is invisible. In a game it never happens — and
 * that is the whole shape of the bug rather than a detail. A game asks for a different
 * intensity many times a frame, so the cache misses constantly and C306 is recharged
 * constantly. A screen drawn ENTIRELY AT ONE INTENSITY asks for the same z for ever: the
 * first frame charges the capacitor and no frame after it ever writes Z again.
 *
 * It needed both halves to appear. via_setup's SR prologue stopped priming Z, and frame_begin's
 * restoring set_z went with it — for a good reason, it was charging C306 three times a frame
 * for one value. What neither noticed is that the count went from three to ZERO for anything
 * that does not change its brightness.
 *
 * So the cache stays — it is worth a lot in a real scene — and once a frame it is declared
 * stale, which costs the frame's first intensity command and nothing else: when the value
 * has not changed, `hold_between` returns its minimum window, because all it has to make up
 * is one frame of leakage. */
static int s_z_stale = 1;

static void set_z(int z, uint32_t delay)
{
    if (s_z == z && !s_z_stale) return;
    s_z_stale = 0;
    delay = hold_between(s_z, z, uvm2_hold_z_min, uvm2_hold_z_max);
    s_z = z;
    if (BEAM_VIA_SR) {
        /* THE BRIGHTNESS BATCH, as measured in a bus capture (ORA=z+4 ORB=84+9 ORB=81):
         * TWO ORB writes, without a "disable first" step — selection and enable change in
         * ONE write and the picture is clean, so the extra step was over-caution. The hold
         * window is fixed (9 cycles). */
        /* BLANK BEFORE MOVING Z.
         *
         * The SR=00 has to sit right against the brightness batch and BEFORE it:
         *     4:08 5:00 | a:00 | 1:78 0:84 0:81
         * and we had it afterwards:
         *     4:08 5:00 | 1:78 0:84 0:81 | a:00
         * i.e. we were changing the intensity WITH THE BEAM STILL LIT — and with the SR in
         * mode 110 the beam stays alive for 8 more cycles, so the stroke that has just
         * finished takes a final stretch at the NEXT one's brightness. See the note on the
         * SR and blanking for why SR=00 does not blank immediately. */
        beam_off_and_wait_h(UVM2_SR_A_ORA);   /* the brightness ORA comes next */
        set_porta((uint8_t)z, 3u);
        emit(UVM2_VIA_PORTB, 0x84u, 8u);            /* mux ON channel 2, a single step */
        emit(UVM2_VIA_PORTB, UVM2_PB_IDLE, 12u);    /* and park at 81 */
        s_portb = UVM2_PB_IDLE;
        return;
    }
    set_porta((uint8_t)z, 0);
    mux_sample(UVM2_MUX_Z, delay);
}

/* X is the live DAC — no sample/hold, so it must be written last before a ramp. */
static void set_x(int x, uint32_t delay)
{
    set_porta((uint8_t)x, delay);
}

static int32_t s_drift_ax, s_drift_ay;   /* see the drift compensation, below */

/* The version WITH DEBT, for chained strokes, plus forgetting the debt on each jump.
 * They live in vectrex-draw so there are not three copies of the same rule. */
void vx_ramp_params_chain(int32_t dx, int32_t dy, int32_t *vx, int32_t *vy, uint32_t *t1);
void vx_chain_reset(void);
void vx_debt_reset(void);
void vx_debt_park(void);     /* after a jump: its own rounding out of the chain's way */
void vx_debt_unpark(void);   /* before a jump: what was parked, back to be absorbed */
/* The jump's half of the debt model: how much to absorb into the dark stretch, and the
 * ledger entry for each ramp actually emitted. See `move_one`, which is the only caller. */
void vx_debt_take(int32_t dx, int32_t dy, uint32_t q, int32_t *ax, int32_t *ay);
void vx_debt_record(int32_t dx, int32_t dy, uint32_t q, int32_t vx, int32_t vy, uint32_t t1);
/* THE JUMP travels blanked: there is nothing to slow down, so it runs at the DAC's full
 * scale like the rest. See `DAC_CAP` in ramp.rs. */
void vx_ramp_params_jump(int32_t dx, int32_t dy, int32_t *vx, int32_t *vy, uint32_t *t1);
void vx_ramp_params_chain_q4(int32_t dx, int32_t dy, int32_t *vx, int32_t *vy, uint32_t *t1);
void vx_ramp_params_jump_q4(int32_t dx, int32_t dy, int32_t *vx, int32_t *vy, uint32_t *t1);
void vx_ramp_params_chain_qn(int32_t dx, int32_t dy, uint32_t q,
                             int32_t *vx, int32_t *vy, uint32_t *t1);
void vx_ramp_params_jump_qn(int32_t dx, int32_t dy, uint32_t q,
                             int32_t *vx, int32_t *vy, uint32_t *t1);
void vx_ramp_params_with_t1(int32_t dx, int32_t dy, int32_t f, uint32_t t1,
                           int32_t *vx, int32_t *vy);

extern volatile uint32_t BEAM_VIA_SR;   /* in vectrex-draw; see via_setup */

/* Blank the beam through the SR if it is lit. With keep-lit (the SR dialect) the PCR blanks
 * NOTHING: EVERY path that moves the beam outside a stroke — re-zero, recalibration, frame
 * close — has to come through here BEFORE moving, or the traverse comes out drawn (the STAR
 * of rays into the centre seen on the console on 2026-09-03). */
/* HOW LONG THE BEAM REALLY TAKES TO BLANK AFTER BEING ASKED TO.
 *
 * With ACR = 0x98 the shift register runs in mode 110: it shifts 8 bits out at the Phi2 rate
 * and stops, and CB2 (~BLANK) keeps the LAST one. So writing SR = 0x00 does not blank: it
 * blanks EIGHT CYCLES LATER.
 *
 * A clean bus capture leaves 12-13 cycles between SR=00 and the PCR=CC that bites the zero
 * clamp (10 of its 15 clamps). We left ZERO — `SR=00+0 PCR=cc`, in 6 of
 * 10 — so the clamp started dragging the beam to the centre WITH THE BEAM STILL LIT and drew
 * the path: a long line crossing the screen from the object to the centre, which is exactly
 * what the console showed in both photographs on 2026-09-04.
 *
 * The 8 is physics (the 8 shifts); the 12 is the measured gap, with margin. */
#define UVM2_SR_BLANK_CYCLES  12

/* LET THE LAST LIT RAMP FINISH BEFORE CLOSING THE BEAM.
 *
 * `moveto_seq` already does this (H_T1CH_BLANK = 29 against the 11 of "the micro-segment
 * continues"), but there it only covers the blanks IT emits. The ones that come out of this
 * file — set_z's, the zero clamp's — left the T1CH at 11, i.e. 18 cycles short: 29 cases
 * per frame in a measured Major Havoc frame, and each one is a cut ramp, i.e. a short
 * stroke.
 *
 * The 29 is measured in a bus capture: 21 cases with the SR right behind the T1CH, against
 * 175 with a gap of 16 where what follows is always ORA. The gap is not set by the blanking, it is set
 * by how long it takes to get there. See the same numbers in emit.rs. */
#define UVM2_H_T1CH_CONT   11u
#define UVM2_H_T1CH_BLANK  29u

/* MT_CLOSE_BLANK (emit.rs) overrides the 29 here too, so one knob sweeps every blank that
 * closes a lit stroke; 0 = the constant, never below UVM2_H_T1CH_CONT. */
extern volatile uint32_t MT_CLOSE_BLANK;

static void extend_stroke_t1ch(void)
{
    if (s_count == 0u) return;
    uint8_t *p = &s_cmds[s_buf][(s_count - 1u) * 3u];
    uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
    if (((v >> 8) & 0xFu) != (uint32_t)UVM2_VIA_T1CH) return;   /* not closing a ramp */
    uint32_t blank = MT_CLOSE_BLANK ? MT_CLOSE_BLANK : UVM2_H_T1CH_BLANK;
    if (blank < UVM2_H_T1CH_CONT) blank = UVM2_H_T1CH_CONT;
    uint32_t gap = (v >> 12) + (blank - UVM2_H_T1CH_CONT);
    if (gap > 4095u) gap = 4095u;
    s_cycles += cmd_cycles(gap) - cmd_cycles(v >> 12);
    v = (v & 0xFFFu) | (gap << 12);
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16);
}

static void beam_off(void)
{
    if (s_beam_on) {
        extend_stroke_t1ch();
        emit(UVM2_VIA_SR, 0x00, 0);
        s_beam_on = 0;
    }
}

/* Like `beam_off`, but letting the SR finish shifting before the caller does anything that
 * MOVES the beam (the zero clamp, a jump). */
static void beam_off_and_wait_h(uint32_t gap)
{
    if (s_beam_on) {
        extend_stroke_t1ch();
        emit(UVM2_VIA_SR, 0x00, gap);
        s_beam_on = 0;
    }
}

static void beam_off_and_wait(void) { beam_off_and_wait_h(UVM2_SR_A_PCR); }

/* Ramps since the last re-zero. Declared up here because it is cleared by set_zero, which
 * comes before the knob. See uvm2_zero_every. */
static uint32_t s_ramps_from_zero;

static void set_zero(int active, uint32_t delay)
{
    /* The clamp drags the beam to the centre: if it arrives lit, it draws the traverse. And
     * ASKING for the blank is not enough: the SR takes 8 cycles to shift it out. See
     * beam_off_and_wait. */
    if (active) beam_off_and_wait();
    /* EVERY re-zero wipes the accumulated drift, because it puts the beam back at centre.
     * If the accumulator survives, we keep correcting an error that no longer exists — and
     * since re-zeros land in different places depending on the scene, that leftover CHANGES
     * between frames: it shimmers. A deterministic error cannot shimmer.
     *
     * Here and not in frame_begin: re-zeros happen many times inside one frame (one per
     * object, plus the ones the stroke cap inserts). */
    if (active) { s_drift_ax = 0; s_drift_ay = 0; s_ramps_from_zero = 0; }

    s_pcr = (uint8_t)((s_pcr & ~UVM2_PCR_ZERO_OFF) | (active ? 0u : UVM2_PCR_ZERO_OFF));
    emit(UVM2_VIA_PCR, s_pcr, delay);
}

/* `set_ramp` IS GONE. It toggled /RAMP by writing PB7 through PORTB, which is the
 * multicart's beam model; now T1 ends the ramp (ACR = 0x80) and those bits never reach the
 * pin. Leaving it would have been worse than deleting it: a function that compiles, can be
 * called, and does absolutely nothing. */
/* ── Public API ───────────────────────────────────────────────────────────── */

void uvm2_draw_set_scale(uint32_t cycles)
{
    if (cycles < 8u)  cycles = 8u;
    if (cycles > 255u) cycles = 255u;
    s_scale = cycles;
}


/* The VIA bring-up and the sample-and-hold priming, as one unit.
 *
 * It runs at the top of EVERY frame, so all sixteen commands go out again every
 * 20 ms. We used to run it once, from uvm2_draw_init.
 *
 * Two reasons it belongs in the frame:
 *
 *  - the holds are capacitors. Primed once at boot, the zero reference, the Y
 *    hold and the Z hold droop, and the beam's idea of centre and scale drifts
 *    with them — which is the square that starts the right size and then shrinks
 *    and skews.
 *  - the PCR it writes is UVM2_PCR_IDLE, i.e. the zero clamp ASSERTED. Priming
 *    the holds against a clamped integrator gives a real reference; priming
 *    against a free-running one measures the drift instead. We released the
 *    clamp first and then primed, which is that mistake exactly.
 *
 * Sixteen commands is ~40 of the 30000 bus cycles in a frame: 0.13%. */
static void via_setup(void)
{
    s_porta = 0x00;
    s_portb = UVM2_PB_IDLE;
    s_pcr   = UVM2_PCR_IDLE;      /* zero clamp asserted, beam blanked */

    /* Port A all outputs (the DAC); Port B outputs except the comparator input
     * (bit 5) and PB6.  ACR: shift register under phase-2 control, T1 free-run
     * — the same values the Vectrex BIOS programs. */
    emit(UVM2_VIA_PORTA, s_porta, 0);
    emit(UVM2_VIA_DDRA,  0xFF,    0);
    emit(UVM2_VIA_PORTB, s_portb, 0);
    emit(UVM2_VIA_DDRB,  0x9F,    0);
    emit(UVM2_VIA_PCR,   s_pcr,   0);
    /* ACR IS PART OF THE BEAM MODEL, not a loose value:
     *   0x60 -> T1 free-running with PB7 DISABLED; /RAMP is toggled in software via PORTB.
     *   0x80 -> T1 one-shot WITH output on PB7: writing T1CH drops /RAMP and the count
     *           running out raises it. The 6522 ends the ramp, which is what the BIOS
     *           programs and what the shared layer assumes.
     * With 0x80 the PORTB bits that touch PB7 stop reaching the pin, so `set_ramp` does
     * nothing — which is why the shared path does not call it.
     *
     * ACR DEPENDS ON WHO LIGHTS THE BEAM. With our model (beam via PCR) T1 ends the ramp and
     * 0x80 is enough. With the BIOS's (beam via the shift register) you need 0x98, which
     * also puts the SR under phase-2 control — that is what makes writing $FF/$00 there turn
     * CB2 on and off. Both forms are tied to the SAME knob so they cannot end up half set.
     *
     * T2 PLAYS NO PART IN THE BLANKING, AND I ONCE WROTE IT HERE BY MISREADING THE MODE.
     *
     * I set T2 = 0x7530 believing that with ACR = 0x98 the
     * shift register ran FREE at the T2 rate. That is false: bits 4-2 of 0x98 are
     * **110 = shift out under Phi2 control**, which shifts 8 bits and STOPS; free-running at
     * the T2 rate is mode 100. In 110 CB2 keeps the last shifted bit, so 0x01 leaves the
     * beam lit and 0x00 blanked — it is a CLOSE, not a working cycle, and T2 has nothing to
     * do with it. Writing it broke nothing and fixed nothing: the dots at the micro-segment
     * joints were unchanged on the console. We do not need T2 at all.
     *
     * HOW THE BEAM REALLY BLANKS, read off the netlist and not off memory: CB2 (`~BLANK`,
     * IC207 pin 19) is not a digital gate — it pulls the Z node through R315 (2.2k) against
     * diode D302, whose cathode is the brightness amplifier's output (IC303C). CB2 low sinks
     * Z and blanks; CB2 high leaves Z at whatever the sample-and-hold is holding. */
    emit(UVM2_VIA_ACR,   BEAM_VIA_SR ? 0x98 : 0x80,    BEAM_VIA_SR ? 23u : 0u);

    /* Prime each sample/hold channel from a DAC value of 0: zero reference,
     * then Y, then Z.  Without this the integrators start wherever the analog
     * section powered up. */
    if (BEAM_VIA_SR) {
        /* THE FRAME PROLOGUE: the 5 writes right behind the ACR=0x98, as measured on a
         * bus capture of a clean frame:
         *
         *     PCR=CC  clamp ON
         *     ORB=03  mux closed, selection at 1
         *     ORA=00  DAC to zero
         *     ORB=E2  channel 1 (zero reference) open: primed to ZERO
         *     ORB=E1  closed
         *
         * AND NOTHING ELSE: it primes neither Y nor Z here. We did fourteen writes — priming
         * Y, priming Z to 0x7F and a set_z to put it back — before the Z the game asks for,
         * i.e. THREE charges of C306 per frame where one is enough. Y and the centre are left
         * to the zero block, which comes right after the Z and releases the clamp itself.
         * See uvm2_frame_begin. */
        /* The gaps are measured in the same capture: the prologue is not only the list of
         * writes, it is also the rhythm they come out at. We had them at zero. */
        emit(UVM2_VIA_PCR,   0xCC, 6);
        emit(UVM2_VIA_PORTB, 0x03, 0);
        emit(UVM2_VIA_PORTA, 0x00, 5);
        emit(UVM2_VIA_PORTB, 0xE2, 9);    /* channel 1's window */
        emit(UVM2_VIA_PORTB, 0xE1, 58);   /* and its settling before the Z */
        s_pcr = 0xCC; s_portb = 0xE1; s_porta = 0x00; s_porta_stale = 0;
        s_pos_x = 0; s_pos_y = 0; s_stage_owed = 1;
        return;
    }
    set_porta(0x00, 0);
    mux_sample(UVM2_MUX_ZEROREF, UVM2_HOLD_DELAY);
    mux_sample(UVM2_MUX_Y,       UVM2_HOLD_DELAY);
    /* THE Z CHANNEL IS PRIMED AT FULL SCALE. The preamble is `ORA=7F, ORB=84 (channel 2),
     * ORB=81` — it primes the brightness hold with 0x7F, not with zero like the other two.
     * We primed it to 0 along with the rest, so between the priming and the game's first
     * SET_INTENSITY the beam ran at MINIMUM brightness. Starting at maximum is right, and
     * coming down is cheap: a `set_z` changes it as soon as
     * the game asks for something else. */
    set_porta(UVM2_Z_PRIME, 0);
    mux_sample(UVM2_MUX_Z,       UVM2_HOLD_DELAY);

    s_y = 0; s_z = UVM2_Z_PRIME; s_pos_x = 0; s_pos_y = 0; s_stage_owed = 1;
}


/* ── Per-board calibration: WHERE it would go, and why there is none right now ──
 *
 * The model's knobs are the SAME symbol our own cartridge's firmware uses, but their VALUE
 * does not have to be: they are not repository constants, they are MACHINE calibrations. If
 * this board needs its own values, they are written here at startup — they are AtomicU32
 * Relaxed, i.e. a volatile uint32_t from C — instead of forking the code.
 *
 * TODAY NONE IS NEEDED, and that is a result, not an oversight.
 *
 * ── THE SPEED CAP WAS WITHDRAWN ON 2026-09-09 ──────────────────────────────
 *
 * It was `VCAP` (and `VCAP_JUMP`, and the `VCAP_SLOW` rule), and it got as far as 24:
 * "6.7 cycles of wait per unit of length", measured on dkong's 25m screen on 2026-08-27
 * with clean plateaus (20 and 26 fine, 32 marginal, 40 poor -> 24) and 87 cycles per
 * operation against 109. The measurement was good and the knob was wrong: tuning a GLOBAL
 * render constant against ONE game is overfitting, and here it was paid for twice — at 24,
 * asterock came out at 90k frame cycles, 3x the budget.
 *
 * And the default was the WRONG default besides. Capping the speed below the DAC forces t1
 * to be stretched, and one long ramp does NOT travel what two short ones do: in Major
 * Havoc's score table, VCAP=42 doubled t1 to 16 on 109 of 424 lit strokes (rate 29-31)
 * where t1=8 at rate 49-51 is enough — and those rows came out stacked on the console.
 * The right rule is simpler: t1 is the SMALLEST one that keeps the rate inside the
 * DAC's range. That is what `DAC_CAP` in ramp.rs does today, and it is not an adjustment but
 * the converter's full scale.
 *
 * It is written down here because the 25m measurement is still valid AS a measurement; what
 * was not valid was having a knob for it. */
extern volatile uint32_t MIN_T1, MIN_T1_START, DAC_ZERO, DRAW_SCALE, T1_TRANSPORT;
extern volatile uint32_t T1_JUMP;
/* THE MICRO-SEGMENT GAPS, as globals like the rest of the draw layer's knobs. They were
 * fields of vx_timings and it did NOT work: with both structs the same size and the right
 * value on the C side, Rust produced a gap saturated at 4095 per vector and the frame blew
 * out 30x. See the MT_ORA_Y block in emit.rs. */
extern volatile uint32_t MT_ORA_Y, MT_ORB_KEEP, MT_SR_ON, MT_ORA_X_ON;
extern volatile uint32_t MT_CLOSE, MT_CLOSE_LONG;
extern volatile uint32_t CEILING_RULES, DEBT_ON, INTEGER_STROKE;

/* DAC_ZERO: put PORT A back to zero after each stroke, before blanking the beam. It is one
 * command and one E cycle per LIT stroke. A game sets it with -DUVM2_DAC_ZERO=0 after
 * measuring it on ITS console; without that it is 1 and changes nothing for anyone. */
#ifndef UVM2_DAC_ZERO
#define UVM2_DAC_ZERO 1
#endif

/* Between one list and the next, with the bus free: our own cartridge's BIOS defines it
 * (controllers, PSG). In the .um2 it is not needed: core 1 does it in its loop. */
__attribute__((weak)) void uvm2_frame_gap(void) { }

/* Forward-declared: uvm2_draw_init draws (the Z priming) before the cache defined further
 * down exists, and an unfilled structure is a null function pointer. */
static void vx_cart_refresh(void);

void uvm2_draw_init(void)
{
    /* THE CONSOLE'S CALIBRATION, BEFORE ANYTHING ELSE. The knobs it touches — scale, the
     * ramp's fixed term, the zero reference and the brightness — describe THIS tube, not
     * this game, so they are loaded here and all 44 ports inherit them without touching 44
     * files. If none is saved, nothing changes: `uvm2_config_load` returns 0 and the game
     * keeps whatever it was compiled with, which is the usual behaviour.
     *
     * The WIZARD is deliberately not opened from here: the game owns the frame loop, and
     * launching a user interface from an init function would be a hidden side effect. The
     * game does `if (!uvm2_config_load()) uvm2_config_wizard();`. */
    uvm2_have_calibration = uvm2_config_load();

    /* THE WAY OUT: PCR blanking is still alive for whoever needs it. Since 2026-09-04 the SR
     * dialect is the default (BEAM_VIA_SR starts at 1), so what is needed is a way to turn it
     * OFF, not on. */
#ifdef UVM2_BEAM_VIA_PCR
    BEAM_VIA_SR = 0u;
#endif
#ifdef UVM2_BEAM_VIA_SR
    /* THE BUILD KNOB HAS TO LAND ON THE LIVE SYMBOL. The build script had been defining
     * UVM2_BEAM_VIA_SR since 2026-09-03, but nobody consumed it: BEAM_VIA_SR stayed at its
     * default 0, via_setup emitted ACR=0x80 and the whole SR dialect was a no-op — CB2 stays
     * low through the PCR (0xCC/0xCE) and NEVER lights. In the emulator: a black screen with
     * a perfectly correct list. */
    BEAM_VIA_SR      = 1u;
#endif
    /* No unit is drawn shorter than 8 counts: t1 = max(8, len*scale/127). With MIN_T1=8 and
     * the cap at the DAC's full scale (`DAC_CAP`, ramp.rs) that is exactly the model.
     *
     * THE FLOOR IS THE DEFAULT, BECAUSE IT IS THE OTHER HALF OF THE RULE.
     *
     * It defaulted to 1 — "dkong's ones" — i.e. another global constant tuned against one
     * game, just like the speed cap withdrawn the same day. While the cap was 24 it did not
     * show: no stroke went below 8 because the speed was bounded. Once the cap is released,
     * the floor becomes the only thing preventing a 3-count ramp, which no clean frame ever
     * contains.
     *
     * MEASURED in snowbros, same scene, changing only the cap:
     *     cap 24, floor 1     251 strokes, NONE below t1 = 8
     *     cap 127, floor 1    251 strokes, 68 (27%) with t1 of 3, 4, 6 and 7 -> broken
     * And on the console: "snowbros less broken, but broken too. the framerate is good" —
     * which is exactly the signature: shorter ramps (cheaper frame) and wrong geometry.
     *
     * A game lowers it with -DUVM2_MIN_T1=N if it has a measurement of ITS OWN to justify
     * it. */
#ifndef UVM2_MIN_T1
#define UVM2_MIN_T1 8
#endif
    MIN_T1          = UVM2_MIN_T1;
    MIN_T1_START    = UVM2_MIN_T1;
    /* FIXED-TIME JUMP (the other jump dialect: t1 given, rate variable). With this the DAC
     * cap stops deciding the duration — they are two alternative models of the same jump
     * (fixed rate / fixed time), not two settings that add up. Measured in Major Havoc:
     * t1=31 on 99% of its jumps. See the T1_JUMP block in ramp.rs. */
#ifdef UVM2_T1_JUMP
    T1_JUMP        = UVM2_T1_JUMP;
#endif
#ifdef UVM2_MT_ORA_Y
    MT_ORA_Y        = UVM2_MT_ORA_Y;
#endif
#ifdef UVM2_MT_ORB_KEEP
    MT_ORB_KEEP     = UVM2_MT_ORB_KEEP;
#endif
#ifdef UVM2_MT_SR_ON
    MT_SR_ON        = UVM2_MT_SR_ON;
#endif
#ifdef UVM2_MT_ORA_X_ON
    MT_ORA_X_ON     = UVM2_MT_ORA_X_ON;
#endif
    /* The closing gaps after a lit stroke (16 / 21 / 29 by default): see MT_CLOSE in emit.rs. */
#ifdef UVM2_MT_CLOSE
    MT_CLOSE        = UVM2_MT_CLOSE;
#endif
#ifdef UVM2_MT_CLOSE_LONG
    MT_CLOSE_LONG   = UVM2_MT_CLOSE_LONG;
#endif
#ifdef UVM2_MT_CLOSE_BLANK
    MT_CLOSE_BLANK  = UVM2_MT_CLOSE_BLANK;
#endif
    /* WHO RULES ON SHALLOW DIAGONALS: the minor axis's ceiling (1, the long-standing one) or
     * the speed cap (0). See the `ramp_params_q` note in ramp.rs. Compare on the console
     * before moving the default. */
#ifdef UVM2_CEILING_YIELDS
    CEILING_RULES     = 0u;
#endif
    /* THE DEBT TURNS ITSELF OFF WHEN THE INPUT IS PRECISE.
     *
     * It exists to compensate the rounding of the INPUT: with geometry in 1/16 the residue
     * accumulates and has to be collected. At 1/64 or finer the input is already almost
     * exact and the correction stops removing error and starts ADDING it.
     *
     * MEASURED on a Major Havoc frame, same input geometry, comparing the sequence of lit
     * strokes IN ORDER against the ideal one: with the debt on, 8 of 427 strokes come out
     * +-1 on a rate, and the correction puts every one of them there; without it, 1. The
     * threshold is the same 6 at which the input stops losing rates: see the UVM2_Q_BITS
     * note. -DUVM2_DEBT_OFF / -DUVM2_DEBT_ON force either one. */
#if UVM2_Q_BITS >= 6
    DEBT_ON        = 0u;
#endif
#ifdef UVM2_DEBT_ON
    DEBT_ON        = 1u;
#endif
#ifdef UVM2_DEBT_OFF
    DEBT_ON        = 0u;
#endif
    /* ONE STROKE = ONE RAMP, and it is the default: confirmed on the
     * console on 2026-09-04 (with micro-segments, Major Havoc was dotted; with the whole
     * stroke it comes out clean). See the INTEGER_STROKE note in emit.rs. */
#ifdef UVM2_MICROSEGMENTS
    INTEGER_STROKE    = 0u;
#endif
    DAC_ZERO        = UVM2_DAC_ZERO;
    /* THE SCALE, if the game sets it (-DUVM2_DRAW_SCALE / -DUVM2_T1_TRANSPORT). Without
     * that it keeps the long-standing one. It exists because the good scale was found from
     * the debug panel and EVAPORATED on the first reboot: a live knob is not a decision until
     * it is compiled in. */
#ifdef UVM2_DRAW_SCALE
    DRAW_SCALE      = UVM2_DRAW_SCALE;
#endif
#ifdef UVM2_T1_TRANSPORT
    T1_TRANSPORT    = UVM2_T1_TRANSPORT;
#endif

    s_count = 0;
    via_setup();
    /* PRIMING Z, ONCE AND AT STARTUP. It used to live in via_setup, i.e. once PER FRAME,
     * and now the frame prologue does not prime Z. It is still needed here in
     * case a game draws before its first SET_INTENSITY: without this the beam would run at
     * whatever C306 happened to hold at power-up. Full scale. */
    vx_cart_refresh();         /* this draws before the first frame_begin */
    if (BEAM_VIA_SR) set_z(UVM2_Z_PRIME, UVM2_HOLD_DELAY);   /* s_z_last starts there too */

    uvm2_color_exec = 0;
    uvm2_stats.bus_cycles = uvm2_exec(s_cmds[s_buf], s_count);
    uvm2_stats.commands   = s_count;
    s_count = 0;
}

/* Forget what we believe the hardware holds.
 *
 * set_porta/set_y/set_z skip a write when their cached value already matches —
 * a real saving, since a vector that reuses the same Y costs four commands less.
 * The cache is only valid while NOTHING ELSE drives the DAC or the mux. The
 * joystick conversion does both: one CD4052 serves the pots and the beam on
 * shared select lines, so a SAR sweep on an axis lands in the Y sample-and-hold
 * as a side effect. The software then believes Y is still correct, skips the
 * write, and the frame's first vector is drawn at whatever Y the joystick left —
 * a stray bright segment that FOLLOWS THE STICK. (Seen on hardware 2026-08-04;
 * the cart does not show it because its read_axes re-zeros the beam and its SDK
 * resets its own tracking every frame.)
 *
 * Call this after anything that touches Port A/B outside the draw stream. */
void uvm2_draw_invalidate(void)
{
    s_porta_stale = 1;
    s_y = INT_MIN;
    s_z = INT_MIN;
}

/* Re-prime the beam's sample-and-holds from a DAC value of 0.
 *
 * The analog joystick read does not merely disturb the mux — it WRITES THROUGH
 * it. `read_axis_analog` drives Port B with PB0 low, which ENABLES the CD4052,
 * and the two halves share select lines, so while the SAR sweeps the DAC to find
 * an axis it is simultaneously charging a beam sample-and-hold:
 *
 *     mux channel 0  (joystick X)  ->  Y sample-and-hold
 *     mux channel 1  (joystick Y)  ->  the ZERO REFERENCE capacitor
 *
 * Y is rewritten by the draw path every frame once its cache is invalidated. The zero
 * reference it never rewrites — uvm2_draw_init primed it ONCE at start-up — so
 * after the first joystick read the beam's idea of centre is whatever the SAR
 * left behind. That is the bright streak through the middle of the screen which
 * tracks the stick, in every scene (hardware, 2026-08-04).
 *
 * Cheap: three mux samples, ~9 commands and ~24 bus cycles of a 30000 budget. */
void uvm2_draw_prime_holds(void)
{
    set_porta(0x00, 0);
    mux_sample(UVM2_MUX_ZEROREF, UVM2_HOLD_DELAY);
    mux_sample(UVM2_MUX_Y,       UVM2_HOLD_DELAY);
    set_porta(UVM2_Z_PRIME, 0);          /* full scale, as via_setup does */
    mux_sample(UVM2_MUX_Z,       UVM2_HOLD_DELAY);
    s_y = 0;
    s_z = UVM2_Z_PRIME;
}

/* Defined below with the other knobs; used up here. */
extern volatile int32_t uvm2_zero_settle_e;
extern volatile int32_t uvm2_zero_offset;
extern volatile int32_t uvm2_min_gap;

void uvm2_draw_reset(void)
{
    /* Every path below leaves the beam at the tube's centre, which is not the stage's origin
     * when the stage is offset: a relative caller's first move has to add it (see stage_*). */
    s_stage_owed = 1;
    /* BLANK BEFORE CLAMPING THE ZERO. With keep-lit (the SR dialect) the beam arrives at the
     * re-zero still LIT; the blanking lives in beam_off() and set_zero(1) calls it too, but
     * here we also have to blank BEFORE re-priming the reference (mux). */
    beam_off_and_wait();   /* the SR needs its 8 cycles BEFORE the clamp moves the beam */

    if (BEAM_VIA_SR) {
        /* THE ZERO BLOCK, as measured on a bus capture (x10,517 occurrences, 43 cycles):
         *
         *     PCR=CC +7  clamp ON
         *     ORB=81 +1  mux parked
         *     ORA=00 +6  DAC to zero
         *     ORB=C0 +11 channel 0 (Y) open: Y is re-primed INSIDE the clamp
         *     ORB=82 +1  channel 1 (zero reference) open
         *     ORA=of +7  the OFFSET calibrated per console
         *     ORA=FF +4  the final $FF touch (its meaning is still OPEN; it is reproduced
         *                as measured — the rule is not to invent)
         *     ORB=83 +6  mux closed
         *     PCR=CE +9  clamp released
         *
         * Priming AGAINST the clamp is what this file already argued for in via_setup; here it
         * happens on EVERY re-zero and in 43 cycles, not in our old ~86. The offset is
         * a MACHINE calibration: 0 keeps our current calibration; sweep it on the console. */
        if (s_pos_x == 0 && s_pos_y == 0 && (s_pcr & UVM2_PCR_ZERO_OFF) != 0 && !s_rezero_owed)
            return;                     /* already centred and released: do not repeat */
        s_rezero_owed = 0;
        s_drift_ax = 0; s_drift_ay = 0;   /* what set_zero(1) used to do */
        s_ramps_from_zero = 0;
        /* AND THE DEBT, WHICH HERE IS THROWN AWAY. The re-zero puts the beam back at centre
         * in hardware: what we believed and what is there coincide again, so there is
         * nothing left to owe. A JUMP does not throw it away (see vx_chain_reset): there the
         * beam is still where it was, just somewhere other than where we think. */
        vx_debt_reset();
        emit(UVM2_VIA_PCR,   0xCC, 6);
        emit(UVM2_VIA_PORTB, 0x81, 0);
        emit(UVM2_VIA_PORTA, 0x00, 5);
        emit(UVM2_VIA_PORTB, 0xC0, 10);
        emit(UVM2_VIA_PORTB, 0x82, 0);
        if (uvm2_zero_close_first) {
            int32_t settle, then, cycles;
            zero_ref_plan(uvm2_zero_offset, &settle, &then, &cycles);
            emit(UVM2_VIA_PORTA, (uint8_t)settle, 6);
            /* (its delay and the cycle of the write that closes the channel: `cycles` exposed) */
            if (cycles) emit(UVM2_VIA_PORTA, (uint8_t)then, (uint32_t)cycles - 1u);
        } else {
            emit(UVM2_VIA_PORTA, (uint8_t)uvm2_zero_offset, 6);
        }
        /* THE `ORA=0xFF` GOES BEFORE CLOSING THE MUX. AND I GOT THIS WRONG.
         *
         * I had it inverted on purpose, reasoning that with the reference channel OPEN that
         * 0xFF charges the ZERO REFERENCE capacitor to 127 instead of to the offset — and
         * that reference is the beam's ORIGIN (dx = xsh - rsh, dy = rsh - ysh), so it would
         * displace every vector. I blamed it for some "open vectors and shimmer" that
         * appeared around then.
         *
         * THE CAPTURE PLAYER REFUTES IT: it replays a recorded clean stream byte for byte on
         * our board, in this very order, and the drawing comes out clean with no open
         * vectors. So the mechanism I feared does not happen, or something else compensates
         * for it — and what I was fixing was somewhere else.
         *
         * WHAT that 0xFF is for is still unknown. But not knowing what it is for is no
         * reason to do it differently: the measured order draws clean. */
        /* 2026-12-07, A KNOB AND NOT A CHANGE: uvm2_zero_close_first = 1 closes the channel
         * first (the same cycles, the other order). On an executor whose every write lands on
         * its cycle the captured order is the same every time, whatever the capacitor is
         * caught at; the PiTrex's can land a write a cycle late (hardware/pitrex/board-docs),
         * and a write made late ON PURPOSE just here trembled the whole picture (MGS): the
         * 0xFF was 4 or 5 cycles on the open channel, 0.7 of a DAC step in the origin of
         * every object. With this order the same late writes move nothing (seen on the
         * console, one write in 300 held back at random), and the DAC is given the value the
         * captured order left there (zero_ref_as_captured), so a card's calibration stands. */
        if (uvm2_zero_close_first) {
            /* (after a fractional reference the wait before closing is that value's own) */
            emit(UVM2_VIA_PORTB, 0x83, 3);
            emit(UVM2_VIA_PORTA, 0xFF, 5);
        } else {
            emit(UVM2_VIA_PORTA, 0xFF, 3);
            emit(UVM2_VIA_PORTB, 0x83, 5);
        }
        emit(UVM2_VIA_PCR,   0xCE, 8);
        /* The caches, with the LAST thing actually written: the order is now ORA=FF and
         * then ORB=83, so Port B ends at 0x83 and Port A at 0xFF just the same, but the one
         * that closes the sequence is the ORB. */
        s_pcr = 0xCE; s_portb = 0x83;
        s_porta = 0xFF; s_porta_stale = 0;
        s_y = 0;                        /* channel 0 was left primed at zero */
        s_pos_x = 0; s_pos_y = 0;
        return;
    }

    /* RE-PRIME THE ZERO REFERENCE, THE WAY THE BIOS DOES.
     *
     * Reset0Ref ($F354) falls into Reset_Pen ($F35B), which on EVERY re-zero puts the DAC to
     * zero and gives the reference channel its mux cycle:
     *
     *     CLR <VIA_port_a      ; DAC to zero
     *     STA <VIA_port_b      ; mux=1, disabled
     *     STB <VIA_port_b      ; mux=1, enabled
     *     STB <VIA_port_b      ; again
     *     LDB #$01 / STB       ; disable
     *
     * We did it ONCE PER FRAME, in via_setup. And that capacitor leaks: if the reference has
     * drifted, the "zero" the beam returns to is not the same at the start of the frame as
     * at the end, and the error depends on how many objects were drawn before it — i.e. it
     * CHANGES when a barrel appears. That is shimmer, and it matches what the console
     * showed.
     *
     * It costs three writes and their settling per re-zero. With object boundaries there are
     * few re-zeros, so it comes out cheap. UVM2_NO_REPRIME_ON_RESET disables it for
     * comparison. */
#ifndef UVM2_NO_REPRIME_ON_RESET
    set_porta(0x00, 0);
    mux_sample(UVM2_MUX_ZEROREF, hold_for(0, 0));
#endif

    /* Already centred and already released? Nothing to do — re-zeroing is the
     * single most expensive thing a frame can repeat needlessly. */
    if (s_pos_x == 0 && s_pos_y == 0 && (s_pcr & UVM2_PCR_ZERO_OFF) != 0)
        return;

    set_zero(1, uvm2_zero_settle_e >= 0 ? (uint32_t)uvm2_zero_settle_e
                                       : UVM2_ZERO_BASE + s_scale / 4u);
    set_zero(0, 0);
    s_pos_x = 0;
    s_pos_y = 0;
}

/* The last intensity asked for, which SURVIVES the frame. via_setup() primes Z to 0 every
 * frame, so without this the gap between releasing the clamp and the game's first
 * SET_INTENSITY is travelled with an unknown Z. The right order closes that gap: set Z, and
 * THEN release the clamp. */
static int s_z_last = UVM2_Z_PRIME;   /* otherwise frame_begin undoes the Z priming */
static int s_z_req  = UVM2_Z_PRIME;   /* the same before the brightness gain */

/** The brightness last asked for. `uvm2_config_current` needs it, since it has to be able
 *  to READ the knobs and not only write them. */
int uvm2_draw_intensity_current(void) { return s_z_req; }

/* THE BRIGHTNESS GAIN (UVM2_SETTING_BRIGHT), in percent. Applied HERE because every
 * intensity a game asks for comes through this one function, so one multiply reaches every
 * game, whatever it draws with. Defined here and not in uvm2_config.c so that a build which
 * has the drawing and not the settings still links. */
volatile int32_t uvm2_setting_bright = 100;

/* uvm2_bright_low: a game's own, 0 = off. Every brightness it asks for is raised from below: 0 would become this,
 * 127 stays, the rest in between, and under 16 it goes down to nothing, so that a fade ends in the dark. For a picture
 * with a lot in it drawn dim: to see that, the console's knob has to go so far up that the beam shows where it
 * travels dark (Slug, 2026-12-31: distances at 20 to 34; 60 by eye). */
volatile int uvm2_bright_low;

void uvm2_draw_intensity(int brightness)
{
    if (brightness < 0)   brightness = 0;
    if (brightness > 127) brightness = 127;
    s_z_req = brightness;                 /* what the game asked for: what config reads */
    if (uvm2_bright_low > 0 && brightness > 0 && brightness < 127) {
        const int up = uvm2_bright_low + brightness * (127 - uvm2_bright_low) / 127;
        brightness = brightness < 16 ? up * brightness / 16 : up;
    }
    if (uvm2_setting_bright != 100) {
        brightness = (brightness * (int)uvm2_setting_bright + 50) / 100;
        if (brightness > 127) brightness = 127;
    }
    s_z_last = brightness;                /* what the beam gets, and what re-primes Z */
    set_z(brightness, UVM2_HOLD_DELAY);
}

/* While both deltas are small, trade DAC range for ramp time: doubling the
 * delta and halving the scale draws the same length in half the cycles.  This
 * was left in but disabled. */
/* Doubling dx,dy while halving the ramp draws the SAME vector in half the time:
 * the distance is the DAC value times the ramp duration, so the product is what
 * matters and only the time costs us anything.  Two limits stop the halving.
 *
 *  - The DAC.  Port A is a signed 8-bit converter, so a value can be doubled only
 *    while it is below half of full scale.  That bound is derived from the part,
 *    not chosen: UVM2_DAC_HALF.
 *
 *  - How short a ramp the analog section still integrates linearly.  That number
 *    is NOT known.  It belongs to the integrator's time constant and to the
 *    settling of the sample-and-holds feeding it, and nothing we have measured
 *    pins it down — so it is a build-time knob meant to be SWEPT on hardware with
 *    the geometry in view, not a constant to be tuned by eye.  32 is merely where
 *    it has sat since the fixup was written; it has never been measured, and it
 *    is currently the single biggest term in the frame (the ramp is ~90% of the
 *    time once beam travel is accounted for).
 *
 * Expect a plateau rather than a cliff when sweeping it: take the middle of the
 * range where the picture is still square, not the last value that survives. */
#define UVM2_DAC_FULL_SCALE 128
#define UVM2_DAC_HALF       (UVM2_DAC_FULL_SCALE / 2)

#ifndef UVM2_RAMP_FLOOR
#define UVM2_RAMP_FLOOR 32u
#endif

/* `fixup` IS GONE, and not as a matter of opinion: NOBODY CALLED IT. It doubled the delta
 * and halved the ramp while the DAC had headroom, and its measured justification — "128 of
 * the ~169 cycles per vector were the FIXED ramp" — describes a ramp model this SDK no
 * longer has: since 2026-08-27 the duration comes from the length
 * (t1 = len*DRAW_SCALE/DAC_CAP), so a short stroke no longer pays for a full-range ramp and
 * there is nothing to fix. It sat there defined, without a single call, and
 * `uvm2_draw_set_fixup(1)` in uvm2_svc.c set a flag nobody read — a line that says
 * something is on when it does not exist, which is worse than not having it (the same
 * argument that deleted `set_ramp` a few lines above). */

/* ── Drift compensation ────────────────────────────────────────────────────
 *
 * MEASURED ON THE CONSOLE on 2026-08-12 with a bench that draws a rectangular grid of jumps
 * and lets the correction be adjusted from the controller until it comes out straight.
 * Uncompensated, the grid comes out as a diagonal cascade: the beam does NOT end where it
 * is told, and the error accumulates jump after jump.
 *
 *     X  -16/256  = -0.06 units per jump
 *     Y -112/256  = -0.44 units per jump
 *
 * SEVEN TIMES MORE IN Y, and that has a physical explanation: X goes straight to the DAC,
 * Y goes through the mux and the sample-and-hold. The capacitor is what adds it. That is why
 * EVERY symptom that day was vertical — sagging steps in Y, Kong split in half, the scenery
 * shrunk.
 *
 * The sign says the beam OVERSHOOTS, not that it falls short: the deflection-delay
 * hypothesis said the opposite. It fits with the integrator carrying on for an instant
 * after the ramp is frozen.
 *
 * THE ACCUMULATOR IS WHAT MAKES IT WORK. The error is a FRACTION of a unit, and adding a
 * whole unit per jump goes from "short" to "overshoot" with no middle point (verified: with
 * 1 unit the columns went off the other way). It is carried in 1/256 and only transferred to
 * the delta when a whole unit is complete; the remainder is kept. It is Bresenham: the mean
 * correction is exact even though each step is an integer.
 *
 * It is zeroed in frame_begin: the frame's re-zero wipes the real drift, so carrying the
 * accumulator over would be correcting an error that no longer exists.
 *
 * COST: ZERO bus cycles. It is arithmetic on a delta that was going to be written anyway.
 * To disable it, UVM2_DRIFT_X/Y = 0.
 *
 * ADJUSTABLE HOT, not defines: the bench moves them from the controller and over SWD
 * without recompiling.
 *
 *   uvm2_drift_mode 0 -> the correction follows the SIGN of the jump
 *                   1 -> FIXED direction, always to the same side
 * Those two hypotheses are indistinguishable if every jump goes the same way, which is the
 * flaw the first bench had. With text they separate.
 *
 * ZERO = DISABLED, and it stays that way until it is properly measured. What IS measured is
 * that the error EXISTS and is systematic; the MODEL is not closed: the first bench could
 * not tell whether the correction should follow the sign of the jump or always go to the
 * same side, because all its jumps went the same way. Applying it with the wrong model makes
 * dkong worse (tried: platforms shifted upwards and shimmer when the barrels appear). */
volatile int32_t uvm2_drift_x    = 0;
volatile int32_t uvm2_drift_y    = 0;
volatile int32_t uvm2_drift_mode = 0;


void uvm2_draw_drift_reset(void) { s_drift_ax = s_drift_ay = 0; }

static int drift_fix(int d, int32_t *acc, int32_t cte)
{
    if (cte == 0) return 0;
    if (uvm2_drift_mode == 0 && d == 0) return 0;   /* signed: no jump, no error */
    *acc += cte;
    int32_t integer = *acc / 256;
    *acc -= integer * 256;
    if (uvm2_drift_mode) return (int)integer;        /* fixed direction */
    return (d > 0) ? (int)integer : -(int)integer;    /* with the jump's sign */
}


/* ── Sink into the SHARED draw layer ───────────────────────────────────────
 *
 * The beam model no longer lives here: it lives in `vectrex-draw`, the same crate our own
 * cartridge's firmware links. What is left on this side is stacking up the commands the
 * model emits — which is the only thing that really differs between the two boards.
 *
 * There is no second path: the layer lives in `../vectrex-draw`, in this same tree, and
 * CMake builds it. There is ONE beam model. */

struct vx_sink {
    void *ctx;
    void (*emit)(void *, uint32_t, uint32_t, uint32_t);
    void (*wait_ramp)(void *, uint32_t, int32_t);
    void (*beam_blanked)(void *);
    void (*y_held)(void *, int32_t);
    /* THE ORDER AND THE COUNT HAVE TO MATCH `CSink` in vectrex-draw/src/emit.rs.
     * These three used to be declared separately, in a `vx_sink_extra` NOBODY CONSUMED: the
     * emitter asks for them, but Rust's `CSink` did not have them, so they always returned
     * the trait's default (false) and the UVM2 paid for the Y sampling and the blank/lit
     * pair on EVERY vector. Our own cartridge's firmware does implement them — it uses the
     * crate as an rlib — which is why only one of the two boards had the emitter
     * optimisations they share. */
    int  (*y_can_skip)(void *, int32_t);
    int  (*beam_is_lit)(void *);
    void (*beam_lit)(void *);
    int  (*x_can_skip)(void *, int32_t);
    /* AT THE END, like the other optional ones: whoever does not fill it in keeps the old behaviour. */
    void (*extend_last)(void *, uint32_t);
};
struct vx_timings { uint32_t e6809_q8, y_mux_q8, moveto_settle_q8, beam_on_q8;
                    int32_t blank_settle_q8; uint32_t keep_lit; uint32_t x_settle_q8;
                    /* The micro-segment gaps, in E cycles. 0 = the long-standing value
                     * (the cadence measured on a bus capture of Asteroids). They are
                     * parameterised because one cadence does not fit every title. See the
                     * block in emit.rs. */
                    uint32_t mt_ora_y, mt_orb_keep, mt_sr_on, mt_ora_x_on; };
extern volatile uint32_t UNITS_CONTINUE;   /* in emit.rs */
void vx_moveto_seq(struct vx_sink *, int32_t vx, int32_t vy, uint32_t t1,
                   const struct vx_timings *);
void vx_draw_line_patterned_seq(struct vx_sink *, int32_t vx, int32_t vy, uint32_t t1,
                                const struct vx_timings *, const uint16_t *gaps, uint32_t n);
void vx_draw_line_seq(struct vx_sink *, int32_t vx, int32_t vy, uint32_t t1,
                      const struct vx_timings *);
void vx_ramp_params(int32_t dx, int32_t dy, int32_t *vx, int32_t *vy, uint32_t *t1);

/* The delay arrives in Q8 of an E cycle; the command field is an integer, so resolution has
 * to be dropped. IT IS TRUNCATED, not rounded.
 *
 * Rounding to nearest looks correct — truncating biases the gaps downwards — and that is why
 * I wrote it that way. But OUR CARTRIDGE TRUNCATES: `e6809_raw` does `cycles / 256` and
 * `stream_park(n - 1)`, so with E6809_SCALE_Q8 = 64 a gap of `e(2)` is 128 Q8 and there it
 * waits ZERO. Rounding, here it waited ONE. That is ~6 gaps per vector: with 300 vectors,
 * about 1,800 extra E cycles per frame — 6% of the 30,000 budget, on a board that was
 * already not making it.
 *
 * Between "correct in the abstract" and "what the other board does", the second wins: two
 * implementations of the same model that round differently are two models.
 *
 * EXTENDING THE GAP OF THE LAST COMMAND ALREADY EMITTED.
 *
 * WHY IT IS NEEDED. MEASURED on a bus capture of a Major Havoc frame: the gap needed after
 * `T1CH` is 11 E cycles when the micro-segment CONTINUES, and 16 when the next step
 * blanks the beam — the separation is perfect, 175 of 175. It is physical: the last ramp of
 * a lit stroke has to FINISH before the beam is closed; cutting it at 11 makes the stroke
 * short, which is the signature of the dots.
 *
 * And it goes here, not in `draw_line_seq`, because the one that blanks is the NEXT call
 * (`moveto_seq` or the re-zero): the stroke's emitter cannot know when it emits. */
static void vxs_extend_last(void *ctx, uint32_t extra_q8)
{
    (void)ctx;
    if (s_count == 0u) return;
    uint32_t d = extra_q8 / 256u;
    if (d == 0u) return;
    /* The 24 bits already packed: data in 0-7, register in 8-11, gap in the top 12.
     * ONLY the gap is touched; data and register are copied as they are. */
    uint8_t *p = &s_cmds[s_buf][(s_count - 1u) * 3u];
    uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
    uint32_t gap = (v >> 12) + d;
    if (gap > 4095u) gap = 4095u;
    s_cycles += cmd_cycles(gap) - cmd_cycles(v >> 12);
    v = (v & 0xFFFu) | (gap << 12);
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16);
}

/* ONE DAC SAMPLE, PUT INTO THE LIST. See uvm2_smp.h for the model; what justifies
 * the PLACE is this:
 *
 * It is called right before a `T1CL`, and there the previous ramp's timer has
 * ALREADY expired (its gap is 11 cycles for a count of 8), so PB7 is high and the
 * integrators are frozen. Writing Port A does not move the beam — but Port A is
 * the X rate the coming ramp will use, so the last write RESTORES `s_porta`.
 * Without that, the next stroke is drawn at the speed of an audio sample.
 *
 * It is four commands (data, BDIR up, BDIR down, restore X) and it touches
 * neither the PCR nor the ACR nor the shift register: nothing the beam model
 * considers its own, beyond the Port A it hands back as it found it. The visible
 * price is that this point of the stroke sits 4 cycles longer with the beam
 * parked, on top of the ~18 it already sits in every micro-segment — 22% more
 * brightness on one micro-segment in six. If it shows on the console, the knob is
 * UVM2_SMP_HZ. */
static void smp_inject(void)
{
    uint8_t v, base, freeze;

    if (!uvm2_smp_active()) return;           /* safety net: the caller already tests it */
    if (!uvm2_smp_due(s_cycles, &v)) return;

    base = (uint8_t)(s_portb & (uint8_t)~0x18u);   /* the rest of Port B, without BC1/BDIR */

    /* IF THE RAMP IS OPEN, FREEZE IT FIRST — and this is what lets a sample go out
     * during the inter-frame rhythm as well as inside a stroke.
     *
     * Before a T1CL the timer has expired on its own and PB7 is already high: nothing
     * to do. But `frame_filler` runs with ACR=0x18, which takes PB7 away from T1 and
     * leaves the ramp OPEN for its whole zero-reference alternation, using Port A as
     * the discharge current. Writing a sample there without freezing would inject a
     * wrong drive into the integrator — which is why injection used to skip that block
     * entirely. Measured on hardware once the frame was paced at 40 Hz, skipping it
     * left a gap of 7689 bus cycles, 5.1 ms of every 26 with no audio at all: a fifth
     * of the frame silent, which is a buzz, not grain.
     *
     * Freezing costs two commands and pauses the discharge for the six cycles the PSG
     * write takes. It introduces no error — a frozen integrator holds — it only spends
     * about 6% of that block's integration time, which `frame_filler` absorbs by
     * emitting fewer alternation units. */
    freeze = (uint8_t)((s_portb & UVM2_PB_RAMP_OFF) == 0u);
    if (freeze) emit(UVM2_VIA_PORTB, (uint8_t)(base | UVM2_PB_RAMP_OFF), 0);

    /* One full PSG write: address latch, then the data byte. */
#define SMP_PSG(reg, val)                                    \
    do {                                                     \
        emit(UVM2_VIA_PORTA, (reg),            0);           \
        emit(UVM2_VIA_PORTB, base | 0x18u,     0);           \
        emit(UVM2_VIA_PORTB, base,             0);           \
        emit(UVM2_VIA_PORTA, (val),            0);           \
        emit(UVM2_VIA_PORTB, base | 0x10u,     0);           \
        emit(UVM2_VIA_PORTB, base,             0);           \
    } while (0)

    if (uvm2_smp_needs_latch()) {
        /* THE MIXER FIRST, ONCE PER LIST: with its tone bit enabled the channel gates a
         * square wave and the volume only scales it — a tone, not the sample. */
        SMP_PSG(7u, uvm2_smp_mixer());
        /* And leave the volume register addressed, so the rest are three commands. */
        emit(UVM2_VIA_PORTA, UVM2_SMP_REG,     0);
        emit(UVM2_VIA_PORTB, base | 0x18u,     0);
        emit(UVM2_VIA_PORTB, base,             0);
    }
#undef SMP_PSG

    emit(UVM2_VIA_PORTA, v,                    0);
    emit(UVM2_VIA_PORTB, base | 0x10u,         0);   /* BDIR = write the data */
    emit(UVM2_VIA_PORTB, base,                 0);   /* the PSG latches on this fall */
    if (s_portb != base && !freeze) emit(UVM2_VIA_PORTB, s_portb, 0);
    if (freeze) emit(UVM2_VIA_PORTB, s_portb, 0);  /* ramp open again, as it was */
    emit(UVM2_VIA_PORTA, s_porta,              0);   /* the X rate the ramp needs */
}

static void vxs_emit(void *ctx, uint32_t reg, uint32_t data, uint32_t delay_q8)
{
    (void)ctx;
    /* THE AUDIO GAP, BEFORE STARTING THE RAMP. It goes here and not in `emit` on
     * purpose: `emit` is also called by via_setup's prologue, by the recalibration
     * and by the inter-frame rhythm, and in those three the beam is NOT parked
     * (the rhythm opens the ramp through PORTB and uses Port A as the
     * zero-reference discharge alternation). This path is the drawing one, which
     * is the only one with the guarantee. */
    /* `uvm2_smp_active()` is a `static inline` over an integer (uvm2_smp.h): this is a
     * test, not a call. Without it, every T1CL entered `smp_inject` just so its first line
     * could ask the same thing from another translation unit — two calls per ramp in a game
     * with no audio. Exactly the same semantics. */
    if (reg == UVM2_VIA_T1CL && uvm2_smp_active()) smp_inject();
    /* A ramp started with the clamp on draws nothing where it was asked: see
     * uvm2_stats.ramps_clamped and the note in move_abs_internal. */
    if (reg == UVM2_VIA_T1CH && (s_pcr & UVM2_PCR_ZERO_OFF) == 0) s_ramps_clamped++;
    /* set_porta owns the Port A cache, and the model writes PORTA on its own account.
     * Without this the cache would believe a value that is no longer in the DAC and would
     * skip the next write — a fault that only shows up now and then, which is the worst
     * kind. */
    if (reg == UVM2_VIA_PORTA) { s_porta = (uint8_t)data; s_porta_stale = 0; }
    /* CLAMP BEFORE PACKING. The command puts the delay in `delay << 20`, so a value wider
     * than 12 bits spills into the register and data fields: corrupt commands and a black
     * screen, without a single warning. It was uncovered by a negative beam_on that wrapped
     * around in a uint32_t. It is the same family as the 8192 cap that dropped commands
     * silently — a silent limit is not a limit. */
    uint32_t d = delay_q8 / 256u;
    /* IF THE MODEL ASKS FOR A GAP, LET THERE BE AT LEAST ONE CYCLE.
     *
     * The truncation is deliberate — our own cartridge does it, and two implementations that
     * round differently are two models — but HERE e6809_q8 is 64, not 256. In that unit the
     * grid is in quarters: e(1), e(2) and e(3) are worth 0.25, 0.50 and 0.75 cycles and
     * VANISH ENTIRELY. On our own cartridge, with 256, e(1) is worth a whole cycle. So the
     * two boards are NOT equalised: the UVM2 loses gaps the other one has.
     *
     * Measured consequence in the real list: 593 consecutive writes to ORA/ORB with a gap of
     * zero, 9% of the commands, and 438 of them ORB->ORA — inhibit the mux and write the X
     * DAC in the next E period. Malban warns about exactly that: "it can sometimes be
     * problematic to have ORB / ORA be set too fast without a delay", and that it depends on
     * the console.
     *
     * uvm2_min_gap = 1 sets the floor; 0 keeps the long-standing truncation. */
    if (uvm2_min_gap && delay_q8 && d == 0u) d = 1u;
    if (d > 4095u) d = 4095u;
    emit(reg, data, d);
}

/* NOTHING IS POLLED HERE. On our own cartridge this asks the VIA's T1 flag, like the BIOS;
 * here the list is replayed by an executor that does not read, and reading the VIA in the
 * middle of a list while we drive the data bus is what caused the ghost vectors. The ramp is
 * counted and that is it — and that difference is WRITTEN into the trait, not hidden.
 *
 * ── AND HERE IS THE BUG THAT COST THE AFTERNOON OF 2026-08-18 ───────────────
 *
 * The delay CANNOT hang off the previous command when that command is T1CH.
 *
 * This board's executor holds R/W LOW through all the delay cycles, with the address and
 * data still driven. Its own comment says why that is allowed:
 *
 *     "every register we write (PORTA, PORTB, PCR, ACR, DDRx) takes the same value
 *      IDEMPOTENTLY, which is why the executor holds R/W low for the whole command"
 *
 * That list was written for a model that never writes T1 and toggles /RAMP through PORTB.
 * Ours writes T1CH — and writing T1C-H **restarts the timer**. It is not idempotent.
 *
 * Hanging the delay off that write makes the VIA re-trigger T1 on EVERY E cycle: PB7 stays
 * low, the integrator does not stop where it should, and the last re-trigger starts a whole
 * count that runs on past the delay. Hence the strokes that overshoot, the drawing coming
 * out bigger than it should, and vertices that do not meet — with the arithmetic coming out
 * perfect, which is what threw six hypotheses in a row off the scent.
 *
 * SOLUTION: the delay is carried by a HARMLESS command behind it. T1LL (the low-byte latch)
 * is rewritten with the same value: writing it touches neither the count in progress nor
 * reloads anything in one-shot mode, so repeating it 95 times does absolutely nothing. It
 * costs one command per vector. */
static void vxs_wait_ramp(void *ctx, uint32_t t1, int32_t extra_q8)
{
    (void)ctx;
    /* SIGNED: negative = blank BEFORE the ramp finishes. It is genuinely needed — measured
     * on the console, raising the delay WIDENS the gap at the vertices, i.e. the knee is
     * below zero. */
    int32_t d = (int32_t)t1 + extra_q8 / 256;
    if (d < 0) d = 0;
#if defined(UVM2_PIO_STREAM) && !defined(UVM2_CMDS_IN_PSRAM)
    /* NO CARRIER: the delay is FOLDED into the previous command. The rewritten T1LL was the
     * delay's carrier for the SIO executor, which holds the write through the wait and
     * cannot hang the delay off T1CH (see the note above). The PIO stream parks with the
     * PARK pattern between commands — it rewrites nothing — so there the delay can live in
     * the field of the command already in the list. A clean frame needs no T1LL writes at
     * all (226 per frame was the big remainder when we compared against a bus capture);
     * this leaves it at 0.
     * SRAM only: patching the list after the fact breaks the PSRAM signature, and the SIO
     * path keeps the carrier because there it really is necessary. */
    if (s_count > 0u && d > 0) {
        uint8_t *p = &s_cmds[s_buf][(s_count - 1u) * 3u];
        uint32_t v = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
        uint32_t cur  = v >> 12;
        uint32_t room = UVM2_CMD_MAX_DELAY - cur;
        uint32_t take = (uint32_t)d < room ? (uint32_t)d : room;
        v = (v & 0x0FFFu) | ((cur + take) << 12);
        p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16);
        s_cycles += cmd_cycles(cur + take) - cmd_cycles(cur);   /* not through emit: counted by hand */
        d -= (int32_t)take;
    }
    while (d > 0) {                /* very rare remainder (>4095): chained carriers */
        uint32_t chunk = d > (int32_t)UVM2_CMD_MAX_DELAY ? UVM2_CMD_MAX_DELAY : (uint32_t)d;
        emit(UVM2_VIA_T1LL, t1 & 0xFFu, chunk);
        d -= (int32_t)chunk;
    }
#else
    if (d > 4095) d = 4095;        /* the field is 12 bits */
    emit(UVM2_VIA_T1LL, t1 & 0xFFu, (uint32_t)d);
#endif
}

static void vxs_y_held(void *ctx, int32_t vy) { (void)ctx; s_y = (int)vy; }

/* Does the Y S&H already hold this value? The data was already tracked — `set_y` does the
 * same `if (s_y == y) return;` — but the emitter could not consult it and re-emitted the
 * three sampling writes and their charge window. MEASURED in dkong: Y changes on 91% of the
 * vectors, so this fires on the remaining 9%; it is not the big lever, but it is exact and
 * costs nothing. */
static int vxs_y_can_skip(void *ctx, int32_t vy)
{
    (void)ctx;
#ifdef UVM2_NO_Y_SHORTCUT
    /* DIAGNOSTIC KNOB: never skip the Y sampling. It exists because this shortcut is the
     * ONLY asymmetry between the two axes (X reads the live DAC, which invalidates itself;
     * Y believes it remembers what a capacitor is holding), and the measured symptom is
     * asymmetric too: in one frame our list integrates X 168 / Y 173 and the beam draws
     * X 207 / Y 45. Turning it on and re-measuring separates "the S&H does not hold what we
     * think" from any other cause, with a single variable. */
    (void)vy; return 0;
#else
#ifdef VPY_MEASURE_ROUNDING
    { extern volatile int probe_a, probe_b, probe_c;
      probe_a++; if (s_y == (int)vy) probe_b++; probe_c = s_y; }
#endif
    return s_y == (int)vy;
#endif
}

/* THE BEAM, FOR `keep_lit`. Without these two the emitter ALWAYS believes the beam is
 * blanked: with `uvm2_keep_lit = 1` it would take the "light it" branch on every vector and
 * never blank, so the beam would stay lit while the next vector's DACs are being set up and
 * would smear the screen. That is why they go with the knob, not before it. */
static int  vxs_beam_is_lit(void *ctx)  { (void)ctx; return s_beam_on; }
static void vxs_beam_lit(void *ctx)     { (void)ctx; s_beam_on = 1; }
static void vxs_beam_blanked(void *ctx) { (void)ctx; s_beam_on = 0; }

/* X has no sample-and-hold: the DAC holds the LAST thing written to PORT_A, and `s_porta`
 * already tracks that (`vxs_emit` updates it on every write, including the Y sampling ones
 * and the CLR to zero). So no new cache is needed: asking it is exactly the right question,
 * and it invalidates itself. */
static int vxs_x_can_skip(void *ctx, int32_t vx)
{
    (void)ctx;
    return !s_porta_stale && s_porta == (uint8_t)(int8_t)vx;
}

static struct vx_sink vx_cart_sink(void)
{
    struct vx_sink s = { 0 };
    s.emit = vxs_emit;
    s.wait_ramp = vxs_wait_ramp;
    s.y_held = vxs_y_held;
    s.y_can_skip = vxs_y_can_skip;
    s.beam_is_lit = vxs_beam_is_lit;
    s.beam_lit = vxs_beam_lit;
    s.beam_blanked = vxs_beam_blanked;
    s.x_can_skip = vxs_x_can_skip;
    s.extend_last = vxs_extend_last;
    return s;
}

/* The gaps, with the SAME values as our own cartridge.
 *
 * They used to be set to values measured on a bus capture (e6809 with no discount, 3 and 16
 * E cycles) on the reasoning that importing ours would be tuning blind. The result was worse
 * than either option: OUR speed model with timings measured for a different one, a
 * combination nobody had tested. If it is to
 * be unified, it is unified whole — and if something later has to be separated, it is
 * separated with a measurement in front of it.
 *
 * Equivalences, from the firmware:
 *   E6809_SCALE_Q8    = 64        -> as-is, it is already Q8
 *   Y_MUX_ECYC        = 14 E
 *   BEAM_ON_DELAY_CYC = 200 CPU   -> 2 E cycles   (CPU_PER_ECYCLE = 100)
 *   BLANK_SETTLE_CYC  = 1100 CPU  -> 11 E cycles
 *   BEAM_KEEP_LIT     = 0
 *
 * THEY ARE STILL FROM ANOTHER CONSOLE. One console is not evidence: they were measured on
 * ours, against our bus path. They are the starting point of the sweep, not the end — but at
 * least it is now ONE coherent configuration.
 *
 * ADJUSTABLE HOT, not defines. On this board they cannot be touched over SWD — one write
 * stops the core and it does not come back, and resetting drops you into the menu — so the
 * way in is the CONTROLLER, the same way the drift bench did it. Volatile and not static:
 * they have to survive the linker and be visible.
 *
 * MEASURED ON THIS CONSOLE on 2026-08-18 with the beam-tuning bench, adjusting from the
 * controller and watching the pentagon's vertices. With 16 and 2 the corners opened up; with
 * 12 and 0 they close. A small spur is left at the top vertex.
 *
 * And they are NOT our own cartridge's (11 and 2), which is the point: this is MACHINE
 * calibration. The 11/2 came from a bisection on OUR console, with a different bus path and
 * a different deflection amplifier. Here, what you see here rules.
 *
 * `beam_on = 0` deserves a note: light the beam AT THE SAME TIME as the ramp starts. On our
 * console that leaves a bright dot at the departing vertex, which is why there is a 2; here
 * the transport already inserts its own E period between the two writes, so the explicit
 * delay is redundant. The same physical quantity, paid for by someone else. */
volatile int32_t uvm2_beam_on_e = 0;        /* E cycles between starting and lighting */
/* RUN-TIME KNOBS, not constants. On this board nothing can be read over SWD — the core
 * drives the bus with its E phase locked to the clock and stopping it is a phase violation —
 * so sweeping a constant cost one flash per value. These are adjusted from the service menu
 * with the controller, with the fps alongside.
 *
 * y_mux: the Y mux window. It was 2 and somebody raised it to 14 (see emit.rs). That is 12 E
 * cycles on EVERY operation that changes Y: ~5400 per frame, 3.6 ms.
 * keep_lit: keep the beam lit between chained segments, which saves the pair of BLANK writes
 * and their settling. It has never been tried here.
 *
 * 4, MEASURED ON THIS CONSOLE on 2026-08-27 and not inherited. Plateau: 11 (which is what
 * came from our own cartridge), 8, 6, 4 and 2 all draw correctly WHILE PLAYING — with big Y
 * jumps, which is when the sample-and-hold has the worst of it — and 0 BREAKS. Centre of the
 * plateau: 4. It is worth 5 of the 93 cycles per operation. It used to be the 6809's gap of
 * 12 minus the write's own cycle. */
/* THE ZERO CLAMP, which until today was a worst-case constant.
 *
 * `UVM2_ZERO_BASE + s_scale/4` gives 85 E cycles and they are paid IN FULL on every re-zero,
 * wherever the beam happens to be. MEASURED on 2026-08-27 by reading the command list the
 * cartridge was replaying over SWD: 73 re-zeros per frame at 85 = 6205 cycles, 9.5% of the
 * frame and the second largest cost after the ramp.
 *
 * And the 45 comes from nowhere: its comment said "centring cost" and nothing else. The BIOS
 * does not help, because it DOES NOT WAIT — `Reset0Ref` ($F354) drives /ZERO low, does
 * Reset_Pen's mux cycle and RTS. On the Vectrex the zero stays asserted while the 6809 goes
 * off to do something else, so there the duration is set by the program, not by the routine,
 * and there is no number to copy.
 *
 * Since there is nothing to derive it from, it is swept on the console with the drawing in
 * front of you, the same way y_mux was. Every cycle taken off it is worth 73 frame cycles.
 * With 0 it has to BREAK: that is the test that the knob reaches the drawing.
 *
 * ONLY THE PER-OBJECT RE-ZERO. The end-of-frame clamp (uvm2_frame_end) keeps the constant:
 * it happens once, it does not weigh anything, and shortening it only risks burning a dot.
 *
 * A game can fix it in its Makefile (-DUVM2_ZERO_SETTLE_E=N) after measuring it on its own
 * console; without that it is -1 and changes nothing for anyone. */
#ifndef UVM2_ZERO_SETTLE_E
#define UVM2_ZERO_SETTLE_E (-1)
#endif
volatile int32_t uvm2_min_gap = 0;   /* see the note in vxs_emit */
volatile int32_t uvm2_zero_settle_e = UVM2_ZERO_SETTLE_E;   /* <0 = ZERO_BASE + scale/4 */
/* THE ZERO REFERENCE. The zero block loads this value into the reference channel, and that
 * channel is the beam's ORIGIN (dx = xsh - rsh, dy = rsh - ysh): if it is not the one the
 * machine expects, the WHOLE frame comes out displaced.
 *
 * 7 WAS MEASURED on a bus capture of a clean Major Havoc frame: the nine writes of its zero
 * block match ours register for register and gap for gap except this one, ORA=07 where we
 * put ORA=00. Other Vectrex software also writes a NON-ZERO value there; the BIOS puts 0.
 *
 * It can be overridden per game with -DUVM2_ZERO_OFFSET if some console asks for another:
 * this is machine calibration, not a universal constant. */
/* HOW MANY RAMPS BETWEEN ZERO CLAMPS.
 *
 * MEASURED on a bus capture of a clean Major Havoc frame: 12 zero blocks in the BODY of the
 * frame, separated by 72, 66, 55, 73, 67, 57, 52, 55, 52, 61 and 59 ramps — median
 * 59, and far tighter by ramp count (12% spread) than by time (20%).
 *
 * WE CLAMPED ONCE PER FRAME, and the position error accumulated across all 616 ramps with
 * nothing wiping it: on the console, each row of the high-score list came out further right
 * and further down than the one above, in a staircase. The list is correct — integrated as a
 * beam it ends 1.4 units from what was asked — so what drifted was the INTEGRATOR, and the
 * only thing that works against that is going back to zero.
 *
 * THIS EXISTED, BUT IN THE LAYER ABOVE: `VPY_MAX_CONSECUTIVE_DRAWS` lives in sdk_rp2350.c,
 * i.e. only the SBT ports have it. A bench (or a game) calling the SDK directly NEVER
 * re-centred. Bounding the drift is not an optimisation of an optional layer: it goes here,
 * and it acts as a FLOOR — any re-zero, wherever it comes from, resets the counter, so if the
 * layer above already clamps more often, this one never fires.
 *
 * 0 disables it. */
#ifndef UVM2_ZERO_EVERY
#define UVM2_ZERO_EVERY 0   /* the COUNT net: off; distance rules (UVM2_ZERO_JUMP) */
#endif
volatile int32_t uvm2_zero_every = UVM2_ZERO_EVERY;

/* RE-CENTRE WHEN THE JUMP IS LONG — THE CRITERION, MEASURED.
 *
 * Pairing every blanked transport in two bus captures with whether it carries a zero block in
 * front, over 2020 transports across 8 frames:
 *
 *     the 66 it re-centres:  min 20.1  median 42.0  max 82.0 units
 *     the 1954 it does not:  p90 3.5   p99 20.2   max 37.1
 *
 * So: **re-centre when the beam is about to travel far**, not every N ramps. With the
 * threshold at 20 it gets 66 of 66 right and only 22 of 1954 (1.1%) would be spurious. And it
 * makes physical sense: a long jump is where the accumulated error weighs most and where the
 * re-zero is free, because the beam is going to cross the screen anyway.
 *
 * WE re-centred by RAMP COUNT, and that lets long jumps through: measured in mhavoc,
 * transports of up to 102 units with no re-centring. On the console it looked like objects
 * shifting from one frame to the next — "heartbeats".
 *
 * 0 disables it; `uvm2_zero_every` remains as a safety net in case a scene has no long
 * jumps. */
#ifndef UVM2_ZERO_JUMP
#define UVM2_ZERO_JUMP 24   /* the floor both captures share; see move_abs_internal */
#endif
volatile int32_t uvm2_zero_jump = UVM2_ZERO_JUMP;

/* Emit the pen-up when the requested jump measures ZERO. See move_abs_internal. */
#ifndef UVM2_PENUP_ZERO
/* 0 BY DEFAULT, AND NOT OUT OF CAUTION: with the bench's geometry there is no way to know
 * when it applies. The 12 pen-ups in a captured frame carry SR=00/SR=01 around them, but its
 * geometry file only stores the LIT segments — where the pen was lifted is not in the file.
 * Turned on, it fires on all 240 chained strokes (against 12) and sinks the transport similarity
 * from 91.6% to 41.7%. It stays for when the input carries that information. */
#define UVM2_PENUP_ZERO 0
#endif
volatile int32_t uvm2_penup_zero = UVM2_PENUP_ZERO;

/* The staircase of jump durations and its rate cap. See move_one. 0 disables it. */
#ifndef UVM2_STAIR_JUMP
#define UVM2_STAIR_JUMP 1
#endif
volatile int32_t uvm2_stair_jump = UVM2_STAIR_JUMP;
volatile int32_t uvm2_stair_cap  = 120;

/* THE GAME ANNOUNCES THAT IT IS ABOUT TO LIFT THE PEN. It is set before a `move_abs`, and
 * only consumed if that jump turns out to measure ZERO — if it moves, the jump itself blanks.
 * It is needed because "I blanked and lit again" and "I stayed lit" give the SAME geometry:
 * without this hint, two adjacent strokes join with a corner that should not be drawn. */
static int s_penup_pending;
void uvm2_draw_penup(void) { s_penup_pending = 1; }

/* How many "start steps" a jump has to measure to deserve the soft start. The measured
 * threshold is at rate >= 100, i.e. about 20 times the step. 0 disables it. */
#ifndef UVM2_SOFT_START
#define UVM2_SOFT_START 124
#endif
/* The RATE from which the jump carries a tiny unit in front. 124 is the measured minimum;
 * below 124 a captured jump NEVER primes (0 of 179). 0 disables it.
 *
 * IT IS SEEDED FROM THE MACRO. It used to be the literal 124 and `UVM2_SOFT_START` was used
 * nowhere: it was defined above and that was it. So `-DUVM2_SOFT_START=N` compiled without
 * a warning and the threshold stayed 124 whatever happened — a whole sweep measuring the
 * same value. It is the same fault that already cost VK_RUNG_STEP and the draw scale. */
volatile int32_t uvm2_soft_start = UVM2_SOFT_START;

/* EVERY JUMP ON ITS TARGET (uvm2_draw.h): whatever its rate it carries its remainder in the unit
 * in front, whose rate is worked out for the time it really lasts. */
static int s_jump_exact;
void uvm2_draw_jump_exact(int on) { s_jump_exact = on; }

/* THE FRAME CLOSE: neither recalibration to the rails nor silence at the end.
 *
 * It travels with the SR dialect because it is part of that method, not a loose knob. At 0 you get
 * back the BIOS close we used to have — two sweeps to the rails per frame and
 * `uvm2_bus_delay` for the rest — which is what to go back to if frame-to-frame drift ever
 * appears. */
#ifndef UVM2_FRAME_CLOSE
#define UVM2_FRAME_CLOSE 1
#endif
volatile int32_t uvm2_frame_close = UVM2_FRAME_CLOSE;
#define FRAME_CLOSE (BEAM_VIA_SR && uvm2_frame_close)

/* THE FILLER IS SEPARATE FROM THE CLOSE, because the two halves do not cost the same.
 *
 * Measured in the emulator with mhavoc, 199 frames: removing the recalibration is FREE (117
 * frames drawn against 114 with it), but adding the filler drops it to 86 — 26%. The bus
 * takes the same time either way (both close the frame in 30000 cycles; what changes is that
 * one spends them on 220 commands and the other in silence), so the cost is not in the bus
 * but in building and replaying those commands.
 *
 * And the emulator OVERCHARGED: it replays core 1's loop instruction by instruction, whereas
 * on the board it is 220 more commands in the SAME list and the SAME DMA.
 *
 * VERIFIED ON THE CONSOLE on 2026-09-05 with both binaries (same code, only this knob
 * differing): they run EQUALLY smoothly, so the emulator's 26% does not exist on the board.
 * And the filler also SHOWS: without it "the lines of text bunch up a little". Silence does
 * not refresh a capacitor, and the ~3500 cycles of gap between frames are enough for the
 * drawing to compress.
 *
 * It stays on. The knob stays in case some port needs those commands for something else, not
 * because there is any doubt. */
#ifndef UVM2_FRAME_FILLER
#define UVM2_FRAME_FILLER 1
#endif
volatile int32_t uvm2_frame_filler = UVM2_FRAME_FILLER;
#define FRAME_FILLER (BEAM_VIA_SR && uvm2_frame_filler)

#ifndef UVM2_ZERO_OFFSET
/* THE VALUE PRIMED INTO THE ZERO REFERENCE. 0x23 (35) is the factory value Vectorblade uses
 * for its text (`calibrationValue16`); for long strokes it uses 0x56 (86). It used
 * to be 7, i.e. practically the BIOS's 0, which was already written down as wrong. It is
 * calibrated per console — that is what the wizard is for. */
#  if defined(UVM2_PITREX) && defined(__ARM_ARCH) && __ARM_ARCH >= 7
/* The Zero 2's own: 35 already tilts its small text and 86 breaks it, 2 and 5 tilt
 * the menu's lists a little the other way, 6, 9 and 11 are straight (2026-12-19; 9 was that
 * console's calibration on 2026-12-07). */
#    define UVM2_ZERO_OFFSET 9
#  else
#    define UVM2_ZERO_OFFSET 0x23
#  endif
#endif
volatile int32_t uvm2_zero_offset = UVM2_ZERO_OFFSET;
const int32_t uvm2_zero_factory = UVM2_ZERO_OFFSET;   /* what it was built with, whatever a card said since */
volatile int32_t uvm2_y_mux_e = 4;
volatile int32_t uvm2_keep_lit  = 0;
/* A game can fix it (-DUVM2_BLANK_SETTLE_E=N) after sweeping it on its own console. */
#ifndef UVM2_BLANK_SETTLE_E
#define UVM2_BLANK_SETTLE_E 12
#endif
volatile int32_t uvm2_blank_settle_e = UVM2_BLANK_SETTLE_E;  /* E cycles lit after stopping */
/* X DAC SETTLING, before starting the ramp. See x_settle_q8 in emit.rs: Y arrives sampled
 * and held after `y_mux` cycles of window, and X goes straight to the DAC with the ramp
 * starting three commands later. 0 = as before. */
volatile int32_t uvm2_x_settle_e = 0;

/* THE JUMP'S SETTLING. It used to be `k.moveto_settle_q8 = 0u` hard-coded, the ONLY one of
 * vx_timings' six terms that did not come from a knob — and with no measurement behind it.
 *
 * What it does: a blanked jump ends its ramp and the amplifier is still arriving. With 0
 * nothing is compensated, so the beam lands SHORT and everything drawn afterwards starts from
 * the wrong place. In a drawing whose outline is a continuous polyline (no jumps) and whose
 * interior detail is loose strokes (each with a jump in front), the symptom is exactly what
 * the console shows: a perfect outline and a displaced interior.
 *
 * It is left at 0 — the value that was there — so that introducing it changes nothing: what
 * changes is that it CAN NOW BE MEASURED, with the bench and the panel, instead of argued
 * about. */
volatile int32_t uvm2_moveto_settle_e = 0;
/* Frame period in BUS CYCLES, 0 = free. It starts at whatever UVM2_HZ says so nobody's
 * behaviour changes; the panel moves it hot. 30000 = 50 Hz.
 *
 * `used`: without it --gc-sections collects it and the panel cannot find it. It happened to
 * this one and not to the other knobs because those are referenced by vx_cart_timings; only
 * uvm2_frame_end looks at this one, and the linker decided it was surplus. A knob that is not
 * in the ELF cannot be touched hot, which is the whole point.
 *
 * How long the last frame took to draw, WITHOUT the lock's padding. Deliberately separate
 * from `s_frame_cycles`: that one equals the period when the frame fit, so it is no use for
 * finding out whether it fits. */
static uint32_t s_draw_cycles;

/* THE REFRESH IN HERTZ. See the note in uvm2_draw.h: it is a GAME option because it has to
 * match the frequency of the WALL SOCKET, not any preference of ours. The division is done
 * here once and not in every game. */
void uvm2_set_refresh(unsigned hz)
{
    uvm2_pacer_cycles = hz ? (UVM2_BUS_HZ / hz) : 0u;
}

unsigned uvm2_current_refresh(void)
{
    return uvm2_pacer_cycles ? (UVM2_BUS_HZ / uvm2_pacer_cycles) : 0u;
}

int uvm2_refresh_fits(void)
{
    return uvm2_pacer_cycles == 0u || s_draw_cycles <= uvm2_pacer_cycles;
}

__attribute__((used)) volatile uint32_t uvm2_pacer_cycles =
#if UVM2_HZ == 0
    0u;
#else
    UVM2_CYCLES_PER_FRAME;
#endif

static struct vx_timings vx_cart_timings(void)
{
    /* ZEROED ON ENTRY. It used to be filled field by field, and a NEW field that got
     * forgotten comes out with stack garbage — and a garbage gap saturates the command's
     * 12-bit field and blows the frame up (seen: 788,661 cycles with an ORA+4096). */
    struct vx_timings k = (struct vx_timings){0};
    k.e6809_q8 = 64u;
    k.y_mux_q8 = (uint32_t)(uvm2_y_mux_e > 0 ? uvm2_y_mux_e : 0) * 256u;
    k.moveto_settle_q8 = (uint32_t)(uvm2_moveto_settle_e > 0 ? uvm2_moveto_settle_e : 0) * 256u;
    /* Unsigned: a negative beam_on means nothing (you cannot light the beam before the ramp
     * starts), and letting it through wrapped around to ~4 billion. */
    k.beam_on_q8 = uvm2_beam_on_e > 0 ? (uint32_t)uvm2_beam_on_e * 256u : 0u;
    /* 16, NOT our own cartridge's 11. HERE there IS per-board calibration, and this time
     * with a measurement behind it: with 11 the pentagon's corners come out slightly open —
     * the beam blanks BEFORE it finishes arriving. 16 is the value measured for THIS board,
     * and our 11 came from a bisection on OUR console, with a different bus path and a
     * different amplifier.
     *
     * It is the term that turns bright dots at the vertices and open corners into the two
     * ends of one knob. Raise the big one first and one step at a time; `beam_on` stays at 2
     * until it is needed. */
    k.blank_settle_q8 = uvm2_blank_settle_e * 256;
    k.keep_lit = (uint32_t)(uvm2_keep_lit ? 1 : 0);
    k.x_settle_q8 = (uint32_t)(uvm2_x_settle_e > 0 ? uvm2_x_settle_e : 0) * 256u;
    return k;
}

/* ── BOTH OF THEM, ONCE PER FRAME AND NOT TWICE PER VECTOR ──────────────────────────
 *
 * `vx_cart_sink()` fills nine function pointers over a zeroed structure, and
 * `vx_cart_timings()` seven fields reading six knobs. Both used to be built ON THE STACK in
 * every `move_one`, every `delta_one` and every `move_abs_internal` — about 2,262 times per
 * frame in esb (1131 vectors), to produce exactly the same pair of structures.
 *
 * WITHIN A FRAME THEY ARE CONSTANT: the sink is a set of fixed function pointers, and the
 * timing knobs are moved by `uvm2_config_load()` or the calibration wizard, which run OUTSIDE
 * the drawing. Refreshing them in `uvm2_frame_begin` is therefore exact, and the only thing
 * that changes is that a knob moved mid-frame takes effect in the next one — which is a 20 ms
 * frame on a control being turned by hand.
 *
 * Also in `uvm2_draw_init`, because that draws (the Z priming) before the first frame_begin,
 * and an unfilled structure is a null function pointer. */
static struct vx_sink    s_sink_cache;
static struct vx_timings s_k_cache;
static void vx_cart_refresh(void)
{
    s_sink_cache = vx_cart_sink();
    s_k_cache    = vx_cart_timings();
}

/* SPLITTING WHAT DOES NOT FIT IN ONE RAMP — and this was missing entirely.
 *
 * A ramp expresses at most +-127 (vx_ramp_params clamps to (-128,127)), but
 * uvm2_draw_move/delta passed the RAW delta and also updated s_pos with the WHOLE value.
 * Result: every move or stroke longer than 127 units was clipped SILENTLY and the model
 * believed the beam was somewhere it was not, for ever after.
 *
 * MEASURED on the host on 2026-08-24 with the grid bench: a grid written to occupy
 * [-100..100] generated a command stream that took the beam to [-100..444] — four times off
 * screen. On the console that looks like "it draws half of it, jammed against the edge",
 * which is what it was.
 *
 * The RP2350 SDK DID do it ("splits >127 i8 chunks" in beam_draw_to). This one did not:
 * another divergence between the two cartridges that no number gave away.
 *
 * THE SPLIT IS EXACT. The pieces add up to the original delta down to the last bit: the ideal
 * position is accumulated and each piece is the difference against what has already been
 * emitted, so the division error does not accumulate — which is exactly what we were chasing
 * in the game. */
/* THE DRAWER'S INTERNAL UNIT. With -DUVM2_SUBUNITS positions and deltas travel in 1/16 of a
 * device unit along the WHOLE path; without it, in integers, exactly as before (and
 * `ramp_params_q` with exact integer values gives bit-for-bit the same as the old path —
 * there is a test that checks it).
 *
 * WHY. `VS_RND` in sdk_rp2350.c divides the game's coordinates by 127 and ROUNDS TO AN
 * INTEGER before anyone sees them. MEASURED in mhavoc over 81,552 vectors: 0.22 units of
 * error per axis, 3.6% of vectors entirely sub-unit and 0.26% disappearing because both
 * endpoints land on the same point. The hardware's own grid is ~1/20 of a unit (the
 * granularity of the rate at t1=8): we were ten times coarser.
 *
 * The chain's debt did NOT cover this: it corrects the RAMP's residue, and it received i8,
 * i.e. already rounded. They are two different losses.
 *
 * HOW MANY FRACTION BITS the input carries. 4 (1/16) is what the ports use; the comparison
 * bench asks for 8 because at 1/16 10.5% of a captured frame's rates cannot be reproduced —
 * a vector with rate 32 at t1 = 8 measures exactly 1.6 units and 1/16 can only say 1.5625
 * or 1.625.
 * At 1/64 or finer all 210 of the frame come out EXACT.
 *
 * ASKING FOR THE PRECISION IS ALREADY ASKING FOR THE MODE. Until 2026-09-09 the `#else`
 * below REDEFINED to 0 a UVM2_Q_BITS that came from the command line, and it did so
 * silently: a bench was compiled with -DUVM2_Q_BITS=8 and without UVM2_SUBUNITS, so main.c
 * read 8 (its contract `#error` passed), the drawing path read 0, and the table in 1/256 was
 * drawn as if those were whole units. The bench fell from 94.2% to 5.3% of commands identical
 * to the captured frame and everything measured with it was noise. The compiler DID say so — two
 * macro-redefined warnings in the log — and nobody was looking at them. */
#if defined(UVM2_Q_BITS) && (UVM2_Q_BITS > 0) && !defined(UVM2_SUBUNITS)
#define UVM2_SUBUNITS 1
#endif
#ifdef UVM2_SUBUNITS
#ifndef UVM2_Q_BITS
#define UVM2_Q_BITS 4
#endif
#define UVM2_Q (1 << UVM2_Q_BITS)
#else
#ifndef UVM2_Q_BITS
#define UVM2_Q_BITS 0
#endif
#define UVM2_Q 1
#endif

/* HOW FAR A SINGLE RAMP TRAVELS, DERIVED AND NOT CHOSEN.
 *
 * A ramp advances `v * t1 / DRAW_SCALE`, and both of its factors have a cap:
 *   |v| <= 127   the rate is a signed byte in the position DAC
 *    t1 <= 255   T1CH = 0 in every captured frame, i.e. t1 in a byte; measured, from 8 up
 *                to 252, and NOT A SINGLE STROKE SPLIT
 *
 * So the maximum is 127 * 255 / DRAW_SCALE — with the stock scale (160), 202 units. This used
 * to be a plain 127, which comes from nowhere: it split strokes that fit in one pass.
 * MEASURED in dkong, the 25m frame frozen: 16 strokes of 276 came out split, 179 units median
 * and 193 the longest — ALL of them fit in one ramp with the real cap, and none of them
 * with 127.
 *
 * It is computed at run time because DRAW_SCALE is a live variable. */
static inline int uvm2_max_step(void)
{
    /* t1'S CEILING IS DRAW_SCALE, NOT 255 — AND THAT MAKES THE SCALE CANCEL OUT.
     *
     * This used to say (127 * 255) / DRAW_SCALE, giving 202 at scale 160 and 255 at 127. But
     * `ramp_params_q` bounds the time with `.clamp(min_t1, s)`, where `s` IS DRAW_SCALE (and
     * the model's documentation says so: "T1 clamped to [MIN_T1, 0x7F]"). With both factors at
     * their cap:
     *
     *     v * t1 / DRAW_SCALE  =  127 * DRAW_SCALE / DRAW_SCALE  =  127
     *
     * So one ramp reaches 127 device units, WHATEVER the scale. The 255 was the 6522's 16-bit
     * counter cap, not the one the model uses, and that is why the splitter did not split
     * strokes of 128 to 255: they came out clipped and the platforms were left OPEN at one
     * end (seen on the console, 2026-09-11).
     *
     * This replaces an `if (p > 127) p = 127;` placed under `#if UVM2_Q_BITS == 0`. It covered
     * the symptom only on the integer path, so when dkong moved to subunits the clipping came
     * back intact. A derived cap does not need to know which path you came in by. */
    /* -- AND THE CEILING IS NOT ONLY DRAW_SCALE: T1_TRANSPORT IS SMALLER ---------
     *
     * This said `t1_max = DRAW_SCALE`, giving 127 units of reach. But `ramp_params_q` does
     * not clamp t1 to [MIN_T1, s] and leave it there: it also applies `.min(T1_TRANSPORT)`,
     * which is 110 in dkong. With the DAC's limit at 127:
     *
     *     real reach = 127 * min(DRAW_SCALE, T1_TRANSPORT) / DRAW_SCALE = 110
     *
     * So every stroke -- or JUMP, which `uvm2_draw_move` splits with this same limit -- of
     * between 110 and 127 units came out as ONE ramp that cannot get there: t1 pins at 110,
     * the rate it needs exceeds 127, the DAC clips it and the beam lands SHORT.
     *
     * MEASURED on the title frame: 33 of 331 jumps with t1 pinned at 110 and 29 with |v| at
     * 128 (the i8 limit). Each one places its figure in the wrong spot, and since the error
     * depends on the jump's distance, every letter fell at a different Y -- the ragged Y of
     * the text on hardware. dkong's lit strokes never reach 110 (the longest is 49), so the
     * jumps paid for this almost alone.
     *
     * Same fault that left the platforms open -- a split limit that was not the real limit
     * -- and it was fixed halfway: the 255 became DRAW_SCALE and nobody looked at the other
     * factor of the same `.min()`. */
    const int t1_ceiling = (int)T1_TRANSPORT;
    const int t1_max = (t1_ceiling > 0 && t1_ceiling < (int)DRAW_SCALE) ? t1_ceiling : (int)DRAW_SCALE;
    int p = (127 * t1_max) / (int)DRAW_SCALE;
    return (p > 0 ? p : 1) * UVM2_Q;
}
#define UVM2_MAX_STEP uvm2_max_step()



static void move_abs_internal(int x, int y);

/* STOPWATCHES ON A VECTOR'S PATH THROUGH THE BOARD (BIOS only; read over SWD without
 * stopping): [0]/[1] the JUMP's ramp and sequence, [2]/[3] the STROKE's ramp and sequence, in
 * accumulated us (TIMER0 RAWL) and their count. To find out WHERE the 9-11 us per call the
 * table measures actually go, which the emulator's profile cannot see (it counts
 * instructions, not waits). */
#ifdef UVM2_BIOS
volatile uint32_t uvm2_sdk_us[4], uvm2_sdk_n[4];
#define SDK_T0() (*(volatile uint32_t *)0x400B0028u)
#define SDK_ACUM(i, t0) do { uvm2_sdk_us[i] += SDK_T0() - (t0); uvm2_sdk_n[i]++; } while (0)
#else
#define SDK_T0() 0u
#define SDK_ACUM(i, t0) ((void)(t0))
#endif
static void split(int dx, int dy, void (*emit_piece)(int, int))
{
    int m = (dx < 0 ? -dx : dx);
    int my = (dy < 0 ? -dy : dy);
    if (my > m) m = my;
    if (m <= UVM2_MAX_STEP){ emit_piece(dx, dy); return; }

    int n = (m + UVM2_MAX_STEP - 1) / UVM2_MAX_STEP;
    int hx = 0, hy = 0;                       /* what has already been emitted */
    for (int i = 1; i <= n; i++){
        int ox = (dx * i) / n;                     /* ideal position after i pieces */
        int oy = (dy * i) / n;
        emit_piece(ox - hx, oy - hy);
        hx = ox; hy = oy;
    }
}

/* HOW FAR A START RAMP TRAVELS, in internal units: rate 1 for 8 T1 counts. It is not a chosen
 * number — it comes from the same constants as the rest of the drawing. */
int32_t vx_ramp_dist(int32_t v, uint32_t t1, int32_t f);   /* vectrex-draw: travel WITH the tail */
static int start_step(void)
{
    int q = (8 * (1 << UVM2_Q_BITS)) / (int)DRAW_SCALE;
    return q > 0 ? q : 1;
}

static void move_one(int dx, int dy)
{
    /* THE JUMP ABSORBS THE DEBT, which is the half of the model that was never wired up.
     *
     * The debt is "where the beam really is minus where the drawing believes it is",
     * accumulated over every ramp that rounds. `vx_chain_reset` stopped throwing it away
     * some time ago and `ramp_params_jump_with_debt` was written to absorb it here — but
     * nothing ever called that function. Its only entry point, `vx_ramp_params_q4`, has no
     * callers anywhere in the tree, so the jump went through `vx_ramp_params_jump_qn` ->
     * `ramp_params_q` bare: it neither absorbed the debt nor recorded its own.
     *
     * What that left is not "no correction" but correction IN THE WRONG PLACE. The stroke
     * path does chain (`ramp_params_chain_qn` asks for delta + debt), so the whole
     * accumulated debt landed on the first LIT stroke after every jump, stretching it.
     * That is the deformation: strokes landing short and corners not closing.
     *
     * MEASURED with `jump_absorbs_or_not` in ramp.rs, replaying real geometry through
     * the real model, jump-without-debt versus jump-with-debt:
     *
     *     Major Havoc frame, 427 segments    median X  -0.619 -> -0.038   worst -0.895 -> -0.187
     *     Star Wars logo, 149 segs 48 jumps  median X  -0.031 -> +0.000   worst -2.306 -> +1.669
     *
     * The two notes that used to live here and in ramp.rs saying this was tried and came
     * out worse (+705 in X; 86.8 -> 99.8 units over an asterock frame) are both from BEFORE
     * UVM2_SUBUNITS: one was fixed by the "an axis not asked does not move" guard, the
     * other measured in whole units, and its own text says it is not proof either way.
     *
     * THE LEDGER IS KEPT HERE AND NOT INSIDE THE PARAMS FUNCTION, because this is the only
     * place that knows what actually reaches the bus: the duration ladder below replaces t1
     * and recomputes the rates after the ramp is chosen, and the soft start splits the jump
     * into a priming unit plus a long ramp. `vx_debt_take` says how much to absorb,
     * `vx_debt_record` is called once per ramp emitted with that ramp's slice of the
     * request, and the slices add up to the whole jump. */
    vx_chain_reset();
    const int dx_asked_ = dx, dy_asked_ = dy;
    {
        int32_t ax_ = 0, ay_ = 0;
        vx_debt_unpark();       /* the previous jump's own rounding: absorbed here, see ramp.rs */
        vx_debt_take(dx, dy, UVM2_Q_BITS, &ax_, &ay_);
        dx += ax_;
        dy += ay_;
        /* THE BELIEF ABOUT POSITION DOES NOT MOVE WITH THE CORRECTION. The correction aims
         * the real beam; `s_pos` is where the drawing thinks the beam is, and the target it
         * was asked for has not changed. The ramps below advance `s_pos` by the corrected
         * delta, so give it back here — otherwise every jump shifts the model's own idea of
         * the origin by the debt and the next `move_abs` asks for the wrong delta. */
        s_pos_x -= ax_;
        s_pos_y -= ay_;
    }

    /* DRIFT COMPENSATION, BACK AGAIN. It was here — in the jump, which is where it was
     * measured — and it went DEAD in the commit that introduced vectrex-draw: the new path's
     * `return` moved above it and these two lines were left underneath with nobody calling
     * them. `drift_fix` kept compiling, defined and unused across the whole tree.
     *
     * It was not a decision anyone took: it is a regression, and with it a console
     * measurement from 2026-08-12 was lost (X -16/256, Y -112/256, with the drift bench).
     *
     * THE SYMPTOM, seen on 2026-09-14: dkong's menu DRIFTS TO THE RIGHT as it goes down. All
     * four entries are asked for at the SAME x — VK_MENU_X — and each one comes out further
     * right than the one before, in the order they are drawn. It is exactly the diagonal
     * cascade the note below describes.
     *
     * Both values still default to 0, so reconnecting it changes nothing until they are
     * calibrated: what is fixed today is that the knob actually EXISTS.
     *
     * IT DID NOT FIT IN DKONG, AND THAT TURNED OUT TO BE ANOTHER LOST KNOB. That image runs
     * entirely from SRAM and was at 100%; looking for the bytes turned up the fact that the
     * romset buffer — 23 KB occupied FOR THE WHOLE GAME by something only used at startup —
     * could have gone to PSRAM long ago and nobody was defining the symbol. Restored in
     * uvm2.mk, dkong has 18 KB free and this goes in without argument. */
    dx += drift_fix(dx, &s_drift_ax, uvm2_drift_x);
    dy += drift_fix(dy, &s_drift_ay, uvm2_drift_y);

    /* SOFT START FOR FAST JUMPS.
     *
     * MEASURED on a bus capture of a clean Major Havoc frame: 20 of its 26 jumps at rate >= 100
     * (77%) are preceded by a TINY unit — t1 = 8 in all 20, rate |v| <= 4 (almost always +-1)
     * and in the SAME DIRECTION as the jump (X: 20 of 20, Y: 17 of 20). And 10 of its 12
     * departures from a re-zero start that way. We NEVER did it, not once.
     *
     * Physically it is what it looks like: after the zero clamp the integrators are at rest,
     * and a ramp that starts from rest at rate 124 travels short. The preceding unit gets
     * them moving. The symptom on the console was the high-score table with its rows BUNCHED
     * towards the centre — every object landing short — with the list geometrically CORRECT:
     * position error per stroke, median 0.01 in X and 0.06 in Y, worst case 0.42.
     *
     * Its travel is DEDUCTED from the jump, so the final position does not change. */
    int forced = 0;
    int res_tot_x_ = 0, res_tot_y_ = 0;   /* what the priming unit took of the request */
    int32_t px_ = 0, py_ = 0; uint32_t pt1_ = 0;   /* the long ramp, to emit it as computed */
    /* THE JUMP'S PARAMETERS, COMPUTED ONCE. The soft-start test below needs them, and when it
     * does not fire the jump is the same (dx, dy) — so it used to be computed a second time,
     * identically: 0.67 extra ramp_params per vector, ~7% of the list builder on the M33
     * (counted instruction by instruction on the Thumb build, 2026-10-05). The model is pure
     * (it reads its globals and writes nothing), so reusing the result changes no byte of the
     * list; checked by hashing the lists of eleven game frames before and after. The copy is
     * taken BEFORE the soft-start block nudges px_/py_ by one. */
    int32_t jx_ = 0, jy_ = 0; uint32_t jt1_ = 0; int have_j_ = 0;
    if (uvm2_soft_start > 0 || s_jump_exact) {
        /* THE CRITERION IS THE JUMP'S RATE, NOT ITS DISTANCE. Measured over 198 captured
         * transports that move anything: the 19 that carry a tiny unit in front have rate
         * 124..126, and of the 179 that do not, **none** reaches 124. Perfect separation, no
         * overlap.
         *
         * This used to fire on distance and did so on 41 of 43 jumps, against 19 of 198 in the
         * capture — which is why it came out worse on the console. The error was the threshold, not
         * the idea. */
#if UVM2_Q_BITS > 0
        vx_ramp_params_jump_qn(dx, dy, UVM2_Q_BITS, &px_, &py_, &pt1_);
#else
        vx_ramp_params_jump(dx, dy, &px_, &py_, &pt1_);
#endif
        jx_ = px_; jy_ = py_; jt1_ = pt1_; have_j_ = 1;
        const int rate = (px_ < 0 ? -px_ : px_) > (py_ < 0 ? -py_ : py_)
                       ? (px_ < 0 ? -px_ : px_) : (py_ < 0 ? -py_ : py_);
        if (s_jump_exact || rate >= uvm2_soft_start) {
            /* THE TINY UNIT CARRIES THE RESIDUE, not a fixed step.
             *
             * Verified on captured transport #45: the jump asks for -20.25 units in X; the
             * main ramp (-124, t1=26) travels -20.15; the residue is -0.10, which at t1 = 8 is
             * -2 — and -2 is exactly what the capture shows. In Y, the same. So the long ramp
             * is chosen first and whatever is left over goes in front of it.
             *
             * With a fixed +-1 only 5 of 22 match; with the residue, the tiny unit comes out
             * at the measured value. */
            const int t1p = 8;
            /* THE MAIN JUMP TRUNCATES, IT DOES NOT ROUND, when it carries a priming unit.
             *
             * `vx_ramp_params_jump` rounds to nearest, so the long ramp can OVERSHOOT and
             * leave a residue of the opposite sign — and then the tiny unit pushes backwards.
             * Truncating falls short and the residue goes in the same direction as the jump.
             *
             * MEASURED in captured #45: it asks for -20.25 units; at t1 = 26 the exact rate is
             * -124.6. Rounding gives -125, truncating -124, and with -124 the residue is -0.10,
             * which at t1 = 8 is the -2 the capture shows. */
            /* WHAT THE MAIN RAMP TRAVELS COUNTS ITS TAIL, through the model's own helper.
             *
             * This was v * t1 / DRAW_SCALE, written when that was the model's rule. The
             * model has since learnt the ramp's physical tail (T1_EXTRA_Q8: every ramp
             * travels v * (t1 + 2.5)), and the ledger that `vx_debt_record` keeps below
             * counts it — so this block and the ledger disagreed by the tail. On a jump at
             * rate 124 that is ~310 units: the priming unit pushed the beam on by the tail
             * the long ramp was going to travel anyway, the jump landed past its target,
             * and the ledger charged the overshoot to the FIRST LIT STROKE after it. Seen
             * as a deformed first letter on every text row reached by a fast jump — the S
             * of SETTINGS in kuroishi's menu with its top bar 290 units low in the
             * emulator, and on the console the first letter of the credits trembling.
             * `vx_ramp_dist` is the same arithmetic the ledger uses, inverted; one rule, not
             * a second copy of it in C. */
            {
                const long rec = vx_ramp_dist(px_, pt1_, (int32_t)UVM2_Q);
                if ((dx > 0 && rec > dx) || (dx < 0 && rec < dx)) px_ += (px_ > 0 ? -1 : 1);
                const long rey = vx_ramp_dist(py_, pt1_, (int32_t)UVM2_Q);
                if ((dy > 0 && rey > dy) || (dy < 0 && rey < dy)) py_ += (py_ > 0 ? -1 : 1);
            }
            const int rec_x = (int)vx_ramp_dist(px_, pt1_, (int32_t)UVM2_Q);
            const int rec_y = (int)vx_ramp_dist(py_, pt1_, (int32_t)UVM2_Q);
            const int res_x = dx - rec_x, res_y = dy - rec_y;
            if (res_x || res_y) {
                int32_t ax, ay; uint32_t at1;
#if UVM2_Q_BITS > 0
                vx_ramp_params_jump_qn(res_x, res_y, UVM2_Q_BITS, &ax, &ay, &at1);
#else
                vx_ramp_params_jump(res_x, res_y, &ax, &ay, &at1);
#endif
                if (at1 > (uint32_t)t1p) at1 = (uint32_t)t1p;   /* measured: ALWAYS t1 = 8 */
                /* (the rate above is for the time it had before that cap) */
                if (s_jump_exact) vx_ramp_params_with_t1(res_x, res_y, (int32_t)UVM2_Q, at1, &ax, &ay);
                struct vx_sink s0 = s_sink_cache;      /* local copy: the call wants non-const */
                struct vx_timings k0 = s_k_cache;
                /* THE LONG RAMP COMES AFTER THIS ONE, so the beam is blanked BEFORE this
                 * unit and not inside its mux window. See UNITS_CONTINUE. */
                UNITS_CONTINUE = 1;
                vx_moveto_seq(&s0, ax, ay, at1, &k0);
                UNITS_CONTINUE = 0;
                s_pos_x += res_x; s_pos_y += res_y;
                dx -= res_x; dy -= res_y;
                /* This ramp's slice of the ledger. The long ramp below records the rest,
                 * and the two slices add up to the ORIGINAL request — not the corrected
                 * one, or the absorbed debt would be asked for twice and never clear. */
                res_tot_x_ = res_x; res_tot_y_ = res_y;
                vx_debt_record(res_x, res_y, UVM2_Q_BITS, ax, ay, at1);
                s_ramps_from_zero++;
                uvm2_stats.moves++;
                uvm2_stats.ramp_cycles += at1;
                vx_chain_reset();
                /* AND THE LONG RAMP IS EMITTED AS IT WAS COMPUTED, not recomputed over the
                 * already-reduced delta: taking the residue off it shortens it by one t1 and
                 * the rate runs away to 127-128. Measured in captured #45 — (-124, t1=26)
                 * is right and we came out with (-128, t1=25) — and in #393. The ramp is
                 * chosen FIRST and what is left over goes in front; not the other way
                 * round. */
                forced = 1;
            }
        }
    }

    {
        int32_t vx, vy; uint32_t t1;
        s_pos_x += dx;
        s_pos_y += dy;
        /* THE JUMP'S OWN SIGN BIAS IS GONE (2026-09-12), which is what made absorbing the
         * debt here safe. The absorption itself is at the top of this function.
         *
         * Giving jumps their OWN debt was tried and measured worse: over the 255 real jumps
         * of an asterock frame the accumulated error rose from 86.8 to 99.8 units in X and
         * from 91.6 to 100.6 in Y. The reason recorded here was that the jump's error is not
         * a fractional residue another ramp can absorb but a SIGN BIAS of the ramp model --
         * "negative delta X falls 1.3 units short, positive delta Y overshoots by 3.9, the
         * other two directions are exact" -- so asking for "delta + debt" only moves it to
         * another delta with another bias.
         *
         * THAT MEASUREMENT WAS TAKEN IN WHOLE UNITS, BEFORE UVM2_SUBUNITS. Re-measured in
         * Q4 with dkong's configuration (test `jump_bias` in ramp.rs, which ships so
         * this can be re-run):
         *
         *     dx>0 dy=0   X -0.009 (worst -0.12)     dx<0 dy=0   X +0.009 (worst +0.12)
         *     dx=0 dy>0   Y -0.009                   dx=0 dy<0   Y +0.009
         *     ...and the four mixed quadrants the same magnitude
         *
         * No privileged direction is left: all eight are 0.009 units and PERFECTLY
         * ANTISYMMETRIC, which is truncation towards zero and cancels itself along a route
         * with mixed signs. 1.3-3.9 units per jump became 0.009 -- ~150x -- and sub-unit
         * precision did it, not a debt chain.
         *
         * WHAT THIS UNLOCKS: the sign bias is what made reordering unsafe (change the order,
         * change the mix of signs, change the frame's accumulated error, and THAT is what
         * flickers -- see VPY_NO_REORDER in dkong's Makefile). That objection no longer
         * holds on this arithmetic and the reordering is worth retrying.
         *
         * It is still not proof that adding debt would now help: this measures the MODEL's
         * error, and the physical error of the beam (integrator and amplifier) is a separate
         * thing that only the console can measure. */
        /* WITH THE JUMPS' SPEED CAP, not the strokes'. The beam is blanked: slowing it down
         * gives no brightness, it only spends frame. Measured on a bus capture of Asteroids: a
         * clean frame jumps at 1.8x the speed it draws at (median rate 64 against 35), and a
         * jump cost us ~267 cycles where ~32 is enough. */
if (forced) { vx = px_; vy = py_; t1 = pt1_; } else {
        if (have_j_) { vx = jx_; vy = jy_; t1 = jt1_; }   /* same (dx, dy): see jx_ above */
        else {
#if UVM2_Q_BITS > 0
        { uint32_t t0_ = SDK_T0(); vx_ramp_params_jump_qn(dx, dy, UVM2_Q_BITS, &vx, &vy, &t1); SDK_ACUM(0, t0_); }
#else
        vx_ramp_params_jump(dx, dy, &vx, &vy, &t1);
#endif
        }
        /* THE STAIRCASE OF JUMP DURATIONS.
         *
         * A jump's t1 is not COMPUTED: it is PICKED from {8, 18, 31}, the first step whose rate
         * does not exceed 120. Measured over 1041 captured jumps that follow a stroke, that
         * rule explains 1008 (97%), and in the Major Havoc frame it explains ALL of them —
         * including the three that had resisted, where 18 is right and we came out with 9,
         * 13 and 15.
         *
         * It only acts if some step FITS: on long jumps the earlier calculation rules. */
        if (uvm2_stair_jump) {
            static const uint32_t STEPS[3] = { 8u, 18u, 31u };
            /* THE DISTANCE COMES FROM THE DELTA, NOT FROM THE RAMP.
             *
             * Taking it from (rate x t1) looks equivalent and is not: if that ramp SATURATED
             * at +-127 it does not cover the whole delta and the distance comes out short —
             * so the staircase picked a step that does not fit and the rates saturated again.
             * The symptom was (127,127) on a pure-X jump, with vy = 127 where dy = 0. */
            const int adx = dx < 0 ? -dx : dx, ady = dy < 0 ? -dy : dy;
            const long m_q = adx > ady ? adx : ady;          /* in internal units */
            for (unsigned e = 0; e < 3u; e++) {
                /* it fits if  m_q * scale / (Q * step)  <=  cap */
                if (m_q * (long)DRAW_SCALE
                    <= (long)uvm2_stair_cap * (long)UVM2_Q * (long)STEPS[e]) {
                    if (STEPS[e] != t1) {
                        t1 = STEPS[e];
                        vx_ramp_params_with_t1(dx, dy, UVM2_Q, t1, &vx, &vy);
                    }
                    break;
                }
            }
        }
        }
        struct vx_sink sink = s_sink_cache;
        struct vx_timings k = s_k_cache;
        { uint32_t t0_ = SDK_T0(); vx_moveto_seq(&sink, vx, vy, t1, &k); SDK_ACUM(1, t0_); }
        /* The rest of the ledger: whatever the priming unit did not take of the ORIGINAL
         * request, against what this ramp — with whatever t1 the ladder settled on —
         * actually travels. */
        vx_debt_record(dx_asked_ - res_tot_x_, dy_asked_ - res_tot_y_,
                       UVM2_Q_BITS, vx, vy, t1);
        /* What the ledger holds now is this jump's own rounding. Not for the first lit
         * stroke behind it to pay: parked for the next jump. See JUMP_DEBT_PARKS. */
        vx_debt_park();
        s_ramps_from_zero++;
        uvm2_stats.moves++;
        uvm2_stats.ramp_cycles += t1;
    }
}

/* THE API TAKES GAME UNITS, like uvm2_draw_delta and uvm2_draw_move_abs: it multiplies by
 * UVM2_Q internally. This was the only one of the three that did not, and with UVM2_SUBUNITS
 * (Q4) jumps came out 16 times short for anyone calling it in game units: uvm2_text.c (which
 * mixes move and delta with the same coordinates) and SYS_MOVE in uvm2_svc.c. It showed up in
 * our own cartridge's BIOS: dkong's frame box came out 2,256 units wide where the .um2 gave
 * 20,723. move_abs_internal, which works in INTERNAL units, uses the helper below. */
static void move_rel_internal(int dx, int dy){ split(dx, dy, move_one); }
/* 90-DEGREE ROTATION.
 *
 * The Vectrex's screen is VERTICAL and quite a few arcade machines are horizontal: Major
 * Havoc declares 580x500 with no rotation (MAME, mhavoc.cpp:1005), i.e. barely wider than
 * tall, but others genuinely are. Without rotating, the game's wide axis is the tube's narrow
 * one and it sets the scale: the drawing ends up small with unused bands above and below.
 *
 * It is rotated HERE and not in each port for the usual reason: a transformation in the
 * shared layer applies to every game, text included, and there are not two places where it
 * can diverge. It is an axis permutation with a sign, so it costs no precision and does not
 * touch the beam model — what reaches the ramp is still an integer (dx,dy).
 *
 * The direction is clockwise as you look at the screen: what goes right on the arcade machine
 * goes down here. */
static int s_rotate;

void uvm2_draw_rotate(int enable) { s_rotate = enable ? 1 : 0; }
int  uvm2_draw_rotated(void)  { return s_rotate; }

/* ── THE GAME'S PICTURE, FITTED (uvm2_view_field, see uvm2_draw.h) ──────────────────────── */

/* THE TUBE WHEN THE CONSOLE NEVER SAID: what one console showed, measured by photograph
 * (uvm2_config.h, over aspect_q8: "about +-18000 x +-20500"). Used only when win_x, win_y and
 * aspect_q8 are all still at their stock values (15500, 15500, 256), which describe a safe
 * square that every vpy3d game was composed in, not the tube. */
/* (UVM2_VIEW_REF_WIN_X / _Y are in uvm2_draw.h: a layer that fits someone else's picture to
 * the tube needs the same two numbers.) */
#define VIEW_WIN_STOCK    15500
#define VIEW_ASPECT_STOCK 256

static struct {
    int on, x0, x1, y0, y1, aw, ah;
    int32_t key_rot, key_wx, key_wy, key_asp;     /* what the scales were computed for */
    int32_t cx, cy;
    int64_t sx_q16, sy_q16;
} s_view = { .key_rot = -1 };

void uvm2_view_field(int x0, int x1, int y0, int y1, int aw, int ah)
{
    if (x1 <= x0 || y1 <= y0) { s_view.on = 0; return; }
    if (aw <= 0 || ah <= 0) { aw = x1 - x0; ah = y1 - y0; }   /* square units: its own shape */
    s_view.x0 = x0; s_view.x1 = x1; s_view.y0 = y0; s_view.y1 = y1;
    s_view.aw = aw; s_view.ah = ah;
    s_view.key_rot = -1;
    s_view.on = 1;
}

/* The field declared, in the game's units: 1 and {x0, x1, y0, y1}, or 0 if none was. */
int uvm2_view_field_get(int32_t f[4])
{
    if (!s_view.on) return 0;
    f[0] = s_view.x0; f[1] = s_view.x1; f[2] = s_view.y0; f[3] = s_view.y1;
    return 1;
}

/* THE SCALES, for the orientation and calibration in force. Lengths are in y units; an x
 * unit is k = aspect_q8/256 of them wide (vpy3d multiplies x by aspect_q8 to make a circle
 * round, so a physical length L along x takes L*k x units). */
static void view_setup(void)
{
    int32_t wx = uvm2_screen_win_x, wy = uvm2_screen_win_y, asp = uvm2_screen_aspect_q8;
    s_view.key_rot = s_rotate; s_view.key_wx = wx; s_view.key_wy = wy; s_view.key_asp = asp;
    if (wx == VIEW_WIN_STOCK && wy == VIEW_WIN_STOCK && asp == VIEW_ASPECT_STOCK) {
        wx = UVM2_VIEW_REF_WIN_X; wy = UVM2_VIEW_REF_WIN_Y;
    }
    if (asp <= 0) asp = VIEW_ASPECT_STOCK;
    /* The tube's width and height, physical, in y units x 256. */
    const int64_t tw = (int64_t)2 * wx * 256 * 256 / asp, th = (int64_t)2 * wy * 256;
    /* Upright the picture's width goes across (tw); turned, along (th). */
    const int64_t along = s_rotate ? th : tw, across = s_rotate ? tw : th;
    int64_t pw = across * s_view.aw / s_view.ah;        /* as wide as the other side allows */
    if (pw > along) pw = along;                         /* or as the side itself allows */
    const int64_t ph = pw * s_view.ah / s_view.aw;
    /* Back to units: the game's x lies along the device's x upright and along its y turned
     * (uvm2_draw.c's ROTATE swaps them after this). */
    const int64_t span_x = s_rotate ? pw / 256 : pw * asp / (256 * 256);
    const int64_t span_y = s_rotate ? ph * asp / (256 * 256) : ph / 256;
    s_view.sx_q16 = (span_x << 16) / (s_view.x1 - s_view.x0);
    s_view.sy_q16 = (span_y << 16) / (s_view.y1 - s_view.y0);
    s_view.cx = (s_view.x0 + s_view.x1) / 2;
    s_view.cy = (s_view.y0 + s_view.y1) / 2;
}

void uvm2_view_map(int32_t *x, int32_t *y)
{
    if (!s_view.on) return;
    if (s_view.key_rot != s_rotate || s_view.key_wx != uvm2_screen_win_x ||
        s_view.key_wy != uvm2_screen_win_y || s_view.key_asp != uvm2_screen_aspect_q8)
        view_setup();
    *x = (int32_t)(((int64_t)(*x - s_view.cx) * s_view.sx_q16) >> 16);
    *y = (int32_t)(((int64_t)(*y - s_view.cy) * s_view.sy_q16) >> 16);
}

#define ROTATE(X, Y) do { if (s_rotate) { const int rotate_t_ = (X); (X) = (Y); (Y) = -rotate_t_; } } while (0)

/* ── THE GAME'S STAGE: ITS SIZE AND WHERE IT SITS ON THE TUBE (see uvm2_draw.h) ───────────
 *
 * A gain per axis and an offset, applied AFTER the rotation, so they are the tube's own
 * across and up whatever the game's orientation, and after uvm2_view_map (which runs in the
 * caller, on the game's units), so a fitted picture can still be nudged onto an overlay.
 *
 * THE GAIN IS LINEAR, so it goes on every jump and every stroke alike, absolute or relative.
 * THE OFFSET ONLY MEANS SOMETHING FOR A POSITION, and this layer has two kinds of caller: the
 * absolute jumps (v_directDraw32's path, which is every port), where it is added to the
 * target; and the relative ones that start from a re-zero (uvm2_text, VPy), which assume the
 * beam is at the game's origin. For those the origin is OWED from every re-zero until the
 * first thing drawn, and it is paid then: folded into the jump if the game jumps, or as a
 * blanked jump of its own if it strokes straight away.
 *
 * Off (1000, 1000, 0, 0) costs one test per call and changes nothing, which is what every
 * game that never set it gets. */
volatile int32_t uvm2_stage[UVM2_STAGE_SLOTS][4] = {
    { UVM2_STAGE_UNIT, UVM2_STAGE_UNIT, 0, 0 }, { UVM2_STAGE_UNIT, UVM2_STAGE_UNIT, 0, 0 },
    { UVM2_STAGE_UNIT, UVM2_STAGE_UNIT, 0, 0 }, { UVM2_STAGE_UNIT, UVM2_STAGE_UNIT, 0, 0 },
};
/* THE CONSOLE'S PICTURE, SIZE AND POSITION (uvm2_config.h: size_x...): one more gain and
 * offset, applied over the game's stage -- tube = console(stage(picture)) -- so every game,
 * with a stage of its own or none, comes out the size the console was set to. */
volatile int32_t uvm2_screen_size_x = UVM2_STAGE_UNIT, uvm2_screen_size_y = UVM2_STAGE_UNIT;
volatile int32_t uvm2_screen_pos_x, uvm2_screen_pos_y;
static int     s_stage_slot;
static int     s_stage_on;                 /* anything but the identity in force */
static int32_t s_stage_w = UVM2_STAGE_UNIT, s_stage_h = UVM2_STAGE_UNIT;
static int32_t s_stage_x, s_stage_y;       /* the offset, in INTERNAL units */
static int32_t s_stage_wq = 65536, s_stage_hq = 65536;   /* the gains, Q16: the draw path's */
/* (s_stage_owed is declared with s_pos_x, at the top: every re-zero sets it.) */

/* The slot in force, copied out of uvm2_stage[] so the draw path reads plain statics. A value
 * outside its range (a file edited by hand, a struct from an older game) reads as the identity
 * for that axis rather than flinging the picture off the tube. */
void uvm2_stage_refresh(void)
{
    const volatile int32_t *s = uvm2_stage[s_stage_slot];
    const int32_t w = s[0], h = s[1], x = s[2], y = s[3];
    s_stage_w = (w >= UVM2_STAGE_MIN && w <= UVM2_STAGE_MAX) ? w : UVM2_STAGE_UNIT;
    s_stage_h = (h >= UVM2_STAGE_MIN && h <= UVM2_STAGE_MAX) ? h : UVM2_STAGE_UNIT;
    s_stage_x = (x >= -UVM2_STAGE_OFF_MAX && x <= UVM2_STAGE_OFF_MAX) ? x * (int32_t)UVM2_Q : 0;
    s_stage_y = (y >= -UVM2_STAGE_OFF_MAX && y <= UVM2_STAGE_OFF_MAX) ? y * (int32_t)UVM2_Q : 0;
    /* Q16, rounded: per mille is three digits, Q16 resolves 1/65536, so nothing is lost */
    /* the console's over it: a gain on both the stage's gain and its offset, then its own offset */
    const int32_t gw = uvm2_screen_size_x >= UVM2_SCREEN_SIZE_MIN && uvm2_screen_size_x <= UVM2_SCREEN_SIZE_MAX ? uvm2_screen_size_x : UVM2_STAGE_UNIT;
    const int32_t gh = uvm2_screen_size_y >= UVM2_SCREEN_SIZE_MIN && uvm2_screen_size_y <= UVM2_SCREEN_SIZE_MAX ? uvm2_screen_size_y : UVM2_STAGE_UNIT;
    const int32_t gx = uvm2_screen_pos_x >= -UVM2_SCREEN_POS_MAX && uvm2_screen_pos_x <= UVM2_SCREEN_POS_MAX ? uvm2_screen_pos_x : 0;
    const int32_t gy = uvm2_screen_pos_y >= -UVM2_SCREEN_POS_MAX && uvm2_screen_pos_y <= UVM2_SCREEN_POS_MAX ? uvm2_screen_pos_y : 0;
    const int64_t unit2 = (int64_t)UVM2_STAGE_UNIT * UVM2_STAGE_UNIT;
    s_stage_wq = (int32_t)(((int64_t)s_stage_w * gw * 65536 + unit2 / 2) / unit2);
    s_stage_hq = (int32_t)(((int64_t)s_stage_h * gh * 65536 + unit2 / 2) / unit2);
    s_stage_x = (int32_t)(((int64_t)s_stage_x * gw + UVM2_STAGE_UNIT / 2) / UVM2_STAGE_UNIT) + gx * (int32_t)UVM2_Q;
    s_stage_y = (int32_t)(((int64_t)s_stage_y * gh + UVM2_STAGE_UNIT / 2) / UVM2_STAGE_UNIT) + gy * (int32_t)UVM2_Q;
    s_stage_on = s_stage_wq != 65536 || s_stage_hq != 65536 || s_stage_x != 0 || s_stage_y != 0;
}

void uvm2_stage_slot(int slot)
{
    if (slot < 0 || slot >= UVM2_STAGE_SLOTS || slot == s_stage_slot) return;
    s_stage_slot = slot;
    uvm2_stage_refresh();
}

int uvm2_stage_slot_current(void) { return s_stage_slot; }

/* A value times a Q16 gain, rounded. A multiply and a shift: the M33 has no 64-bit divide,
 * and the per-mille division it replaced was a library call on every stroke. */
static inline int stage_mul(int v, int32_t kq)
{
    return (int)(((int64_t)v * kq + 32768) >> 16);
}

/* ONE COPY OF THE STAGE, OUT OF LINE. Written into each draw entry point it came to ~2 KB of
 * SRAM over the whole draw API, and six AAE ports stopped linking (2026-11-29). The entry
 * points only test whether there is anything to do, which is the identity in every game that
 * never set it. */
#define STAGE_ANY() (s_stage_on | s_stage_owed)

/* Before a relative STROKE: the gain, and the origin, if owed, as a blanked jump of its own. */
static __attribute__((noinline)) void stage_rel(int *dx, int *dy)
{
    if (s_stage_on) { *dx = stage_mul(*dx, s_stage_wq); *dy = stage_mul(*dy, s_stage_hq); }
    if (s_stage_owed) {
        s_stage_owed = 0;
        if (s_stage_x || s_stage_y) move_rel_internal(s_stage_x, s_stage_y);
    }
}

/* A relative jump, internal units: the gain, and the origin if a re-zero still owes it. */
static __attribute__((noinline)) void stage_move_rel(int dx, int dy)
{
    if (s_stage_on) { dx = stage_mul(dx, s_stage_wq); dy = stage_mul(dy, s_stage_hq); }
    if (s_stage_owed) { dx += s_stage_x; dy += s_stage_y; s_stage_owed = 0; }
    split(dx, dy, move_one);
}

void uvm2_draw_move(int dx, int dy){ ROTATE(dx, dy); stage_move_rel(dx * UVM2_Q, dy * UVM2_Q); }
/* THE RELATIVE JUMP IN 1/16 OF A UNIT, for VPy (SYS_MOVE_Q4): the compiler carries the
 * position in subunits and asks for the jump in the same ones; without UVM2_SUBUNITS it
 * rounds. */
void uvm2_draw_move_q4(int dx_q4, int dy_q4)
{
    ROTATE(dx_q4, dy_q4);
#if UVM2_Q_BITS > 0
    stage_move_rel(dx_q4, dy_q4);
#else
    stage_move_rel((dx_q4 + (dx_q4 < 0 ? -8 : 8)) / 16, (dy_q4 + (dy_q4 < 0 ? -8 : 8)) / 16);
#endif
}


/* THE DIFFUSION LIVES IN THE SHARED CRATE. It was here for a few hours, and the emulator had
 * another copy, and our own cartridge's firmware did not have it at all — three different
 * decisions about the same rule, which is the form of divergence we had been paying for all
 * day. It is now `vx_ramp_params_chain` in vectrex-draw, and all three use it. */
static void delta_one(int dx, int dy)
{
    int32_t vx, vy; uint32_t t1;
#ifdef VPY_MEASURE_ROUNDING
    /* PROBE: the delta that really reaches the ramp, and what it gives back. On the C side
     * because --gc-sections collects a Rust static even when it is #[no_mangle]. */
    { extern volatile unsigned vpy_red_n, vpy_red_err_c, vpy_red_subunit, vpy_mains_zero;
       }
#endif
    s_pos_x += dx;
    s_pos_y += dy;
    /* Feed the frame's bounding box with the position already in device units. */

#if UVM2_Q_BITS > 0
    { uint32_t t0_ = SDK_T0(); vx_ramp_params_chain_qn(dx, dy, UVM2_Q_BITS, &vx, &vy, &t1); SDK_ACUM(2, t0_); }
#else
    vx_ramp_params_chain(dx, dy, &vx, &vy, &t1);
#endif

    struct vx_sink sink = s_sink_cache;
    struct vx_timings k = s_k_cache;
    { uint32_t t0_ = SDK_T0(); vx_draw_line_seq(&sink, vx, vy, t1, &k); SDK_ACUM(3, t0_); }
    s_ramps_from_zero++;
    uvm2_stats.vectors++;
    uvm2_stats.ramp_cycles += t1;
}

void uvm2_draw_delta(int dx, int dy)
{
    ROTATE(dx, dy);
    dx *= UVM2_Q; dy *= UVM2_Q;
    if (STAGE_ANY()) stage_rel(&dx, &dy);
    split(dx, dy, delta_one);
}

/* THE SAME ONE IN 1/16 OF A UNIT. This is the one that lets you ask for what integers
 * cannot — a stroke of 2.5 units, or one of half a unit, which in integers DISAPPEARS.
 * Without -DUVM2_SUBUNITS it rounds to an integer and behaves like the one above, so a game
 * can always call it. */
void uvm2_draw_delta_q4(int dx_q4, int dy_q4)
{
    ROTATE(dx_q4, dy_q4);
#if UVM2_Q_BITS > 0   /* the API's unit is the INTERNAL one; see UVM2_Q_BITS */
    int dx = dx_q4, dy = dy_q4;
#else
    int dx = (dx_q4 + (dx_q4 < 0 ? -8 : 8)) / 16, dy = (dy_q4 + (dy_q4 < 0 ? -8 : 8)) / 16;
#endif
    if (STAGE_ANY()) stage_rel(&dx, &dy);
    split(dx, dy, delta_one);
}

/* A STRAIGHT LINE WITH GAPS, IN A SINGLE RAMP.
 *
 * `gaps` are (start, end) pairs as FRACTIONS 0..255 of the vector, not T1 counts: the caller
 * knows where a masked stretch begins and ends along the line, and has no business knowing
 * anything about T1. The conversion belongs here.
 *
 * Splitting the line into pieces costs one ramp per piece — two DACs, the T1 count, open and
 * close; this programs it ONCE and only toggles BLANK along the way.
 */
void uvm2_draw_delta_patterned(int dx, int dy, const unsigned char *gaps, int n)
{
    ROTATE(dx, dy);
    if (STAGE_ANY()) stage_rel(&dx, &dy);
    int32_t vx, vy; uint32_t t1;
    s_pos_x += dx;
    s_pos_y += dy;
    /* Feed the frame's bounding box with the position already in device units. */
    {
        const int32_t ux = s_pos_x / (int32_t)UVM2_Q, uy = s_pos_y / (int32_t)UVM2_Q;
        if (ux < s_box_x0) s_box_x0 = ux;
        if (ux > s_box_x1) s_box_x1 = ux;
        if (uy < s_box_y0) s_box_y0 = uy;
        if (uy > s_box_y1) s_box_y1 = uy;
    }
    /* Chained like any other stroke: carrying gaps does not change the fact that it is a
     * ramp that rounds. It was left on the flat variant because dkong does not come through
     * here and nobody looked. */
#if UVM2_Q_BITS > 0   /* the API's unit is the INTERNAL one; see UVM2_Q_BITS */
    vx_ramp_params_chain_q4(dx, dy, &vx, &vy, &t1);
#else
    vx_ramp_params_chain(dx, dy, &vx, &vy, &t1);
#endif
    struct vx_sink sink = s_sink_cache;
    struct vx_timings k = s_k_cache;

    /* fractions -> T1 counts. A gap that rounds down to zero is not emitted: it would cost
     * two bus writes and blank nothing. */
    enum { MAX = 16 };
    uint16_t counts[MAX * 2];
    int m = 0;
    for (int i = 0; i < n && m < MAX; i++){
        uint32_t a = ((uint32_t)gaps[i*2]     * t1) >> 8;
        uint32_t b = ((uint32_t)gaps[i*2 + 1] * t1) >> 8;
        if (b > t1) b = t1;
        if (b <= a) continue;
        counts[m*2] = (uint16_t)a; counts[m*2 + 1] = (uint16_t)b; m++;
    }
    if (m == 0) vx_draw_line_seq(&sink, vx, vy, t1, &k);
    else        vx_draw_line_patterned_seq(&sink, vx, vy, t1, &k, counts, (uint32_t)m);
    uvm2_stats.vectors++;
    uvm2_stats.ramp_cycles += t1;
}

void vx_draw_line_sr_seq(struct vx_sink *, int32_t vx, int32_t vy, uint32_t t1,
                         const struct vx_timings *, const unsigned char *pattern,
                         uint32_t n, uint32_t step);

/* A STRAIGHT LINE WHOSE GAPS COME OUT OF THE SHIFT REGISTER: the BIOS's text.
 *
 * `uvm2_draw_delta_patterned` already programs ONE ramp and toggles BLANK along the way, but
 * it toggles it with the PCR: two commands per gap. With ACR = 0x98 the VIA shifts EIGHT bits
 * out by itself at the Phi2 rate, so one write to the SR paints eight dots — which is how the
 * Vectrex draws its own text, and the reason it fits so much of it.
 *
 * `pattern` is the bytes, one per 8 dots, bit 7 first. IT REQUIRES THE SR DIALECT: with
 * BEAM_VIA_SR at 0 the ACR comes out 0x80, the register does not shift and this paints
 * nothing. The caller chooses `dx` (and with it the ramp speed) so that 8 Phi2 cycles are
 * worth the character width it wants; `step` is the T1 counts between writes and is 8 unless
 * separation between groups is wanted. See draw_line_sr_seq in emit.rs. */
int32_t vx_ramp_dist(int32_t v, uint32_t t1, int32_t f);
int32_t vx_ramp_vel_no_lag(int32_t p, uint32_t t1, int32_t f);

/* HOW MANY T1 COUNTS A SWEEP MAY LAST. It is a cap on TIME, not on characters: it is set by
 * the Y integrator's leakage (see below). 64 counts is ~43 us, about the same as an ordinary
 * game vector. A variable and not a #define so it can be swept on the console.
 *
 * 65535 MEASURED, and the first reading said the opposite because it compared two builds that
 * differed in TWO things. Over the high-score screen, with the re-zeros held equal:
 *
 *     cap 255 : 270 sweeps, 1180 bytes, 51299 cycles
 *     no cap  : 258 sweeps, 1168 bytes, 50375 cycles   -> 924 fewer
 *
 * The 20 extra re-zeros blamed on it came from another flag that was in the same build.
 * Merging the pieces does save the ramps and the sacrificed bytes it promises.
 *
 * It is still the SLANT knob (the Y integrator's leakage: a sweep of 432 counts bends more
 * than one of 252). Lowering it splits the sweeps again. */
volatile uint32_t uvm2_sweep_t1_max = 65535;

/* The sweep itself, its rates and length decided (the two entry points below). */
static int sweep_emit(int32_t vx, int32_t vy, uint32_t t1, const unsigned char *pattern, int fits, int step)
{
    /* The position recorded is the one the ramp REALLY travels: with `t1` fixed, the speed
     * comes out rounded and the distance is not the one asked for. See vx_ramp_dist. */
    const int dx = vx_ramp_dist(vx, t1, (int32_t)UVM2_Q);
    const int dy = vx_ramp_dist(vy, t1, (int32_t)UVM2_Q);
    s_pos_x += dx;
    s_pos_y += dy;
    {   /* the frame's bounding box, in device units */
        const int32_t ux = s_pos_x / (int32_t)UVM2_Q, uy = s_pos_y / (int32_t)UVM2_Q;
        if (ux < s_box_x0) s_box_x0 = ux;
        if (ux > s_box_x1) s_box_x1 = ux;
        if (uy < s_box_y0) s_box_y0 = uy;
        if (uy > s_box_y1) s_box_y1 = uy;
    }

    /* Y, WITH ITS REAL WINDOW. `set_y` scales the sampling time with how far it has to go
     * (hold_between): mux channel 0 is a 10 nF capacitor and the emitter's fixed window — 4
     * cycles — does not discharge it after a large jump. What is left is residual velocity in
     * Y, i.e. a slanted line, and all the more so the higher the text sits. Set here,
     * `y_can_skip` stops the emitter repeating it. */
    set_y((int)vy, 0);

    /* THE SWEEP'S LAST BYTE IS LOST, so one is sacrificed on purpose.
     *
     * The pattern does not start at the same time as the ramp — between the T1CH and the
     * first write there is the lighting gap — so everything runs a little late and the last
     * byte starts shifting just as the ramp ends: its dots are painted with the beam already
     * stopped. On the bench the alphabet was missing F, L and R, which are the sixth and the
     * twelfth with the sweep cutting every six.
     *
     * Lengthening the ramp looked like the cure and it is NOT: it moves the cells and the
     * edge letters came out overlapping, tried with a tail of 8 counts and with a tail of a
     * whole step. What DOES work is putting nothing worth losing there: the last byte is a
     * ZERO and the caller is told one fewer was drawn, so the real last letter always has a
     * whole cell of ramp behind it. It costs one character per sweep. */
    unsigned char tail[64];   /* vx_draw_line_sr_seq's cap (MAX in emit.rs) */
    uint32_t n_emit = (uint32_t)fits;
    int n_reported = fits;
    if (fits > 1 && fits < (int)sizeof tail) {
        for (int i = 0; i < fits; i++) tail[i] = pattern[i];
        tail[fits - 1] = 0x00;              /* the last cell, blacked out */
        pattern = tail;
        n_reported = fits - 1;
    }

    struct vx_sink sink = s_sink_cache;
    struct vx_timings k = s_k_cache;
    vx_draw_line_sr_seq(&sink, vx, vy, t1, &k, pattern, n_emit, (uint32_t)step);
    uvm2_stats.vectors++;
    uvm2_stats.ramp_cycles += t1;
    return n_reported;
}

/* THE SAME, AT A GIVEN SPEED: `speed` is the DAC's value along the game's X.
 *
 * Text is rows, one sweep each, and they have to keep in step. Asked for by distance, each row's
 * speed is rounded from its own length and its own ends: 49 in one and 50 in the next, and at the
 * end of a line of 25 letters its dots were half a letter apart (2026-12-18, the Vectrex
 * emulator). Given the speed, every row has the same, the stage's gain included. Returns the
 * bytes drawn as above, or 0 if the ramp cannot go that fast. */
int uvm2_draw_sweep_sr_speed(int speed, const unsigned char *pattern, int n, int step)
{
    int vx = speed, vy = 0;
    if (n < 1 || step < 1) return 0;
    ROTATE(vx, vy);
    if (STAGE_ANY()) stage_rel(&vx, &vy);          /* a gain is a gain, of a length or of a rate */
    if (vx > 126 || vx < -126 || vy > 126 || vy < -126) return 0;
    uint32_t most = (uvm2_sweep_t1_max > 65535u ? 65535u : uvm2_sweep_t1_max) / (uint32_t)step;
    if (most < 1) most = 1;
    const int fits = (uint32_t)n > most ? (int)most : n;
    return sweep_emit(vx, vy, (uint32_t)fits * (uint32_t)step, pattern, fits, step);
}

int uvm2_draw_sweep_sr(int dx, int dy, const unsigned char *pattern, int n, int step)
{
    /* 65535 AND NOT 255: T1 IS 16-BIT AND THE CLIPPING WAS OURS.
     *
     * It sat at 255 from the moment the slant was measured (the Y integrator's leakage, see
     * below), and that split every line longer than 255/step characters -- 13 at step 18.
     * But the real cap is set by `draw_line_sr_seq`, which takes t1 as a u16, and the Vectrex
     * BIOS proves the hardware does not ask for it: its `Print_Str` ($F495) sweeps the whole
     * string without using T1 at all, opening /RAMP through PB7 and closing it when the loop
     * of register writes ends.
     *
     * `uvm2_sweep_t1_max` is still the slant knob: lowering it splits long sweeps again. What
     * is removed is the fixed ceiling, not the control. */
    uint32_t t1_max = uvm2_sweep_t1_max > 65535u ? 65535u : uvm2_sweep_t1_max;
    ROTATE(dx, dy);
    int32_t vx, vy; uint32_t t1;
    if (n < 1 || step < 1) return 0;
    if (STAGE_ANY()) stage_rel(&dx, &dy);   /* the line's length; the cell cannot stretch (below) */

    /* THE CELL IS THE SHIFTS, AND IT CANNOT BE STRETCHED.
     *
     * There used to be a loop here that lengthened `t1` when the speed saturated, so the ramp
     * would reach the requested end. That is a blunder: the SR's 8 shifts last 8 Phi2 cycles
     * whatever happens, so lengthening the ramp widens the CELL but not the INK — each
     * character ends up as a tiny smudge in an enormous cell. Measured in the emulator over a
     * row of text: lit stretches of 77 units in cells of 987, i.e. 1/12 of what it should be.
     *
     * What CAN be moved is HOW MANY characters fit. The ramp lasts n*step counts and covers
     * whatever it covers at that speed; if the speed goes out of range, fewer characters fit
     * — not a longer ramp. How many were drawn is returned and the caller carries on from
     * there.
     *
     * A SWEEP CANNOT LAST LONG: THE Y INTEGRATOR LEAKS TOWARDS ZERO.
     *
     * Measured on the console (2026-09-21): a line of text comes out STRAIGHT while its Y is
     * zero and tilts more and more the further away it goes. That is dY/dt = -Y/tau: the
     * leakage always pulls towards the centre and is proportional to the height. It is not a
     * count error — it is time. A game vector lasts 20-40 counts (~25 us) and it does not
     * show; a whole-line sweep reaches 255 (~170 us) and it does.
     *
     * So the duration is bounded and as many characters fit as fit. The caller already
     * receives how many were drawn and carries on from there, which is exactly what that
     * return value is for. This is the knob to move if the slant comes back. */
    if (t1_max < 1) t1_max = 1;
    int fits = n;
    for (;;) {
        t1 = (uint32_t)fits * (uint32_t)step;
        if (t1 > t1_max) { fits = t1_max / step; if (fits < 1) fits = 1; continue; }
        /* THE SPEED IS COMPUTED BY `vx_ramp_vel_no_lag` AND NOT BY `..._with_t1`, and the
         * difference was read off the cartridge's own command list: for 14 cells of 122
         * subunits in 140 counts, the latter returns 88 instead of 122 because its model
         * counts the ramp's start-up delay (~54 counts). For a stroke that is fine — only
         * where it ends matters — but the sweep's pattern RUNS OUT at `t1`, so the letters
         * came out at 72% of their width, cramped. Whatever the ramp keeps travelling
         * afterwards is dark tail. */
        vx = vx_ramp_vel_no_lag(dx / n * fits, t1, (int32_t)UVM2_Q);
        vy = vx_ramp_vel_no_lag(dy / n * fits, t1, (int32_t)UVM2_Q);
        if (fits <= 1) break;
        /* 126 AND NOT 120: `vx_ramp_params_with_t1` clips at +-127, and a margin of 7 threw
         * away characters that fit. The big cell in aae_esb gives vx = 122 exactly — with the
         * guard at 120 the sweep split and the line came out incomplete ("REBE FORC ROST" on
         * the bench). One unit of margin is left for the rounding. */
        if (vx <= 126 && vx >= -126 && vy <= 126 && vy >= -126) break;
        fits -= fits / 4 + 1;      /* the speed does not reach: fewer characters per sweep */
    }

    return sweep_emit(vx, vy, t1, pattern, fits, step);
}

/* ── THERE WAS A "RATE LAYER" HERE (uvm2_draw_rate / uvm2_draw_raw), AND IT WAS A MISTAKE ──
 *
 * I wrote it so a test bench could replay a captured stream without rounding positions:
 * you handed it (vy, vx, t1, sr, gap) and it emitted the micro-segment. It was cut as soon as
 * it was seen, and rightly: **that turns the SDK into a pipe**. If the bench hands it the
 * rates, the times and the gaps ready-made, what gets verified is that the pipe carries what
 * is put into it — not that OUR model generates the right calls. To replay a recorded
 * stream as-is there is already a capture player, which uses `uvm2_exec` and does not pretend
 * to be anything else.
 *
 * What is compared has to come in through a game's front door: `uvm2_draw_intensity`,
 * `_move_abs`, `_delta`. That the SDK chooses the rate, the time, the splitting and the
 * re-zeros is PRECISELY what is under test.
 *
 * The technical reason I wrote it is still true and is recorded here: the positions the beam
 * reaches are fractional (v*t1/DRAW_SCALE: 127*8/160 = 6.35) and the API takes integers, so a
 * jump's distance can differ by less than a unit and move its t1 by 1-2 counts. That is a
 * limit of giving coordinates, and a game gives coordinates: it is the correct behaviour, not
 * a defect to be papered over. */

/* BOTH PUBLIC ENTRY POINTS CONVERT TO THE INTERNAL UNIT; THE BODY LIVES BELOW.
 *
 * I got this wrong the first time by chaining them — the integer one called the 1/16 one
 * after multiplying by UVM2_Q — and without the define that multiplied by 1 and divided by
 * 16: the drawing shrank and the jumps went from 180 to 406 per frame. The conversion has to
 * be in EVERY entry point, not chained. */
/* An absolute position onto the stage: the gain about the game's origin, then the offset. */
static __attribute__((noinline)) void stage_move_abs(int x, int y)
{
    if (s_stage_on) {
        x = stage_mul(x, s_stage_wq) + s_stage_x;
        y = stage_mul(y, s_stage_hq) + s_stage_y;
    }
    move_abs_internal(x, y);
}

void uvm2_draw_move_abs(int x, int y) { ROTATE(x, y); stage_move_abs(x * UVM2_Q, y * UVM2_Q); }

void uvm2_draw_move_abs_q4(int x_q4, int y_q4)
{
    ROTATE(x_q4, y_q4);
#if UVM2_Q_BITS > 0   /* the API's unit is the INTERNAL one; see UVM2_Q_BITS */
    stage_move_abs(x_q4, y_q4);
#else
    stage_move_abs((x_q4 + (x_q4 < 0 ? -8 : 8)) / 16,
                   (y_q4 + (y_q4 < 0 ? -8 : 8)) / 16);
#endif
}

/* The body, in the internal unit: `s_pos_*` is in that same unit, so the subtraction is
 * direct and there is no hidden conversion in here. */
static void move_abs_internal(int x, int y)
{
    /* THE DRIFT FLOOR. It goes in the jump and not in the stroke on purpose: clamping the
     * zero drags the beam to the centre, so it can only be done where the drawing was going
     * to jump anyway. `uvm2_draw_reset` leaves `s_pos` at (0,0), so the jump below recomputes
     * itself from the origin. See uvm2_zero_every. */
    {
        /* The transport's distance, in device units. Measured BEFORE jumping, because the
         * re-zero leaves `s_pos` at the origin and afterwards there is no way to know. */
        const int dx = x - s_pos_x, dy = y - s_pos_y;
        const int ax = dx < 0 ? -dx : dx, ay = dy < 0 ? -dy : dy;
        const int m = (ax > ay ? ax : ay) >> UVM2_Q_BITS;
        /* THE DIRECTION, NOT ONLY THE DISTANCE. (This block turned out to be wrong; see the
         * re-measurement immediately below, which replaced it.) */
        /* NEITHER THE SIGN NOR THE 20: BOTH HALVES OF THIS RULE WERE MEASURED AND FALSE.
         *
         * The block above was written off one Major Havoc frame and claimed two things:
         * re-centre from 20 units up, and only when the jump goes LEFT (the "carriage
         * return"). Re-measured transport by transport over TWO bus captures -- 7 frames of
         * each, cut on a $3FFE frame marker:
         *
         *                       never pinches below   pinches going right / left
         *     Vector Kong             28.9 u                  126 / 63
         *     Major Havoc             23.7 u                   35 / 42
         *
         * THE SIGN DOES NOT EXIST. In Vector Kong TWO OUT OF THREE re-zeros go RIGHT --
         * exactly what this condition threw away. In Major Havoc it is 35/42, an even
         * split. It is not a direction rule; it looked like one in mhavoc because that
         * scene is rows of text, so every long jump in it happened to go the same way.
         *
         * AND 20 IS BELOW THE FLOOR OF BOTH. Neither capture re-centres a transport shorter
         * than 23.7 units. We did, and that is where it hurts: the jumps between the letters of
         * dkong's logo measure 20 and 22 units, so we put two pinches INSIDE one figure.
         * Each drags the beam to the centre and forces a flight back, and whatever is drawn
         * after it lands displaced relative to what came before -- the overlapping letters
         * Daniel sees on the console.
         *
         * 24 IS THE FLOOR THE TWO CAPTURES SHARE, and no more than that: above it they
         * disagree (Vector Kong has 28 transports between 24 and 29 that are NOT pinched,
         * and Major Havoc has none in that band). So distance alone does NOT close the
         * rule, and the second criterion is not in these captures. The floor is, and the
         * floor is all that goes here.
         *
         * To re-measure: the clamp-analysis script over either capture's bus.csv. */
        const int far = uvm2_zero_jump > 0 && m >= uvm2_zero_jump;
        const int many = uvm2_zero_every > 0 && s_ramps_from_zero >= (uint32_t)uvm2_zero_every;
        /* AND IF THE CLAMP IS STILL ON, WHATEVER THE DISTANCE. In the SR dialect the frame
         * prologue leaves /ZERO asserted and the only thing that releases it is the re-zero
         * block — which `far` and `many` only ask for on a LONG jump. A frame whose first
         * stroke starts near the centre (a 3D scene looking at its subject: kuroishi's
         * board, the occlusion demo's nearest box) jumped a few units and never released
         * it. Its first strokes were then drawn with both integrators held at the origin:
         * missing from the picture, and lit as a line out of (0,0). With chaining the whole
         * first chain went with it — the "asterisk" of several arms; without it, one line.
         *
         * Found 2026-10-01 by dumping the BIOS's command list over RTT on a frozen frame
         * and replaying it: PCR=CC at command 4, the first chain at 14-44, and the release
         * (PCR=CE) only at 54. Releasing a clamp that is on cannot hurt anything — nothing
         * moves while it is on. uvm2_stats.ramps_clamped proves it stays fixed. */
        const int held = (s_pcr & UVM2_PCR_ZERO_OFF) == 0;
        if (far || many || held) uvm2_draw_reset();
    }
    /* What follows lands on an absolute position, the stage's origin already in it (or not
     * needed: a caller inside this file passes the beam's own). Nothing is owed after it. */
    s_stage_owed = 0;
    int dx = x - s_pos_x;
    int dy = y - s_pos_y;
    if (dx != 0 || dy != 0) s_penup_pending = 0;   /* the jump blanks on its own account */
    if (dx == 0 && dy == 0) {
        /* LIFT THE PEN EVEN WHEN THERE IS NOTHING TO MOVE.
         *
         * The game asks for a jump of ZERO distance: the next stroke starts where the
         * previous one ended. This used to return without emitting anything, and with
         * keep-lit that leaves the beam LIT between the two — i.e. we draw the corner that
         * joins them. The game asked for a jump: it wanted them separated.
         *
         * MEASURED on a captured Major Havoc frame: 12 units of `(0, 0, t1=8)` — an 8-cycle
         * ramp that moves nothing, with the beam blanked — and ALL TWELVE carry `SR=00` and
         * `SR=01` around them. The 228 genuinely chained strokes have no SR write at all. So
         * that unit IS the zero-distance pen-up, and we emitted zero of the 12. */
        const int announced = s_penup_pending;
        s_penup_pending = 0;
        if ((uvm2_penup_zero || announced) && s_beam_on) {
            int32_t vx, vy; uint32_t t1;
#if UVM2_Q_BITS > 0
            vx_ramp_params_jump_qn(0, 0, UVM2_Q_BITS, &vx, &vy, &t1);
#else
            vx_ramp_params_jump(0, 0, &vx, &vy, &t1);
#endif
            struct vx_sink sink = s_sink_cache;
            struct vx_timings k = s_k_cache;
            vx_moveto_seq(&sink, 0, 0, t1, &k);   /* zero rates: it does not move, only separates */
            s_ramps_from_zero++;
            uvm2_stats.moves++;
            vx_chain_reset();
        }
        return;
    }
    move_rel_internal(dx, dy);
}

/* ── Frame ────────────────────────────────────────────────────────────────── */

/* ---- Recalibrate ($F2E6) — THE ROUTINE THIS SDK DID NOT HAVE EITHER ---------
 *
 * The original BIOS calls it EVERY FRAME from `Wait_Recal` ($F192), and it is not a passive
 * zero:
 *
 *     Recalibrate:  LDX #Recal_Points   ; $7F7F,$8080
 *                   BSR Moveto_ix_FF    ; scale $FF, move to (+127,+127)
 *                   JSR Reset0Int       ; integrators to zero
 *                   BSR Moveto_ix       ; move to (-128,-128), SAME scale $FF
 *                   BRA Reset0Ref
 *
 * It sweeps the integrators to BOTH rails and nulls them in between. This SDK only did the
 * equivalent of `Reset0Ref` (`uvm2_draw_reset`), which zeroes the REFERENCE but drains
 * nothing: any residual charge stays where it is.
 *
 * WHY IT IS TRANSCRIBED HERE. On our own cartridge this very thing, on 2026-08-17, was the
 * cause of EVERYTHING accumulating: the drawing collapsed towards Y = 0 and lost intensity,
 * and the 33 VPy tests were useless. With the console switched off for an hour the first boot
 * came out clean and the following ones did not — an hour without mains power was the only
 * drain we had. With `Recalibrate` in place, solved.
 *
 * This SDK had not one reference to $7F7F or to Recalibrate, so it carries the same hole. And
 * it fits the UVM2 flicker that is still unexplained.
 *
 * MAXIMUM SCALE ON PURPOSE. The BIOS asks for $FF and using the current scale will not do: a
 * shorter ramp does not take the integrator to the rail, which is the whole point of the
 * exercise. That is why `s_scale` is saved, forced to 255 and restored.
 *
 * It costs two maximum-scale moves per frame. If it ever needs measuring,
 * -DUVM2_NO_RECALIBRATE removes it.
 */
#ifndef UVM2_NO_RECALIBRATE
/* A move at a FIXED scale, outside the beam model: both need the same thing here — sweep the
 * integrator to the rail — and neither should choose the duration. With T1 active the 6522
 * ends the ramp; without it, PB7 by hand like the rest of that path. */
static void recal_move(int dx, int dy)
{
    set_y(dy, UVM2_HOLD_DELAY);
    set_x(dx, UVM2_HOLD_DELAY);
    /* T1 ends the ramp, not PORTB: with ACR = 0x80 the PORTB bits that touch PB7 no longer
     * reach the pin, so a `set_ramp` here would be a silent no-op and the sweep to the rails
     * — which is THE WHOLE point of Recalibrate — would not happen. */
    emit(UVM2_VIA_T1CL, 255u, 0);
    emit(UVM2_VIA_T1CH, 0u, 255u + UVM2_BLANK_ON_DELAY);
}

static void uvm2_recalibrate(void)
{
    /* INVALIDATE THE CACHES BEFORE SWEEPING, and this is not caution: it is a measured bug.
     *
     * `set_y` and `set_porta` skip the write if they believe the DAC already holds that
     * value. With the shared model what gets written to the DAC is a VELOCITY, and that
     * saturates at +-127 constantly — every vector with |delta| >= 32 gives vx = 127 — so the
     * cache very often believes it is already 127 and SKIPS the move to the rail.
     *
     * And the move to the rail is THE WHOLE point of Recalibrate. Without it the zero
     * reference is not restored and the error accumulates frame after frame: the drawing
     * drifts out of place, which is exactly the symptom we spent an afternoon looking at.
     *
     * The cache belongs to the board; the saturation belongs to the model. Neither is wrong
     * on its own — together they eat the recalibration. */
    uvm2_draw_invalidate();
    uvm2_stats.recals++;

    /* The sweep to the rails is the longest move in the frame: lit, it is the brightest
     * diagonal on the screen. Blank here and do not trust that the frame arrived blanked. */
    beam_off();

    const uint32_t scale = s_scale;
    /* $FF EXPLICITLY, and that is why it CANNOT go through `uvm2_draw_move`: with the T1
     * model active that path would compute its own t1 from the length, and a shorter ramp
     * does not take the integrator to the rail — which is the whole point of the exercise.
     * The same reason the firmware has `recal_moveto` separate from `moveto`. */
    s_scale = 255u;                       /* Moveto_ix_FF: LDB #$FF / STB t1_cnt_lo */

    /* The two points are ABSOLUTE in the BIOS ($7F7F and $8080), and here the moves are
     * relative: go to the rail and cross to the opposite one, which is the same journey — the
     * full outbound and the full return. */
    recal_move(127, 127);                 /* -> (+127, +127) */

    /* Reset0Int ($F36C): LDD #$00CC / STB cntl / STA shift. Here it is the zero clamp, which
     * is what that 0xCC turns on. */
    set_zero(1, UVM2_HOLD_DELAY);
    set_zero(0, UVM2_HOLD_DELAY);

    recal_move(-128, -128);               /* -> (-128, -128), same scale */

    s_scale = scale;
    uvm2_draw_reset();                    /* Reset0Ref */
}
#endif

/* ARTIFICIAL DELAY BETWEEN FRAMES, to separate PSRAM from TIME.
 *
 * With the list in PSRAM the drawing collapses to x=y, and everything else has already been
 * ruled out: the data is byte-for-byte identical (signed at both ends), the time per vector
 * is the same, the phase is correct, both cores are innocent and during the drawing there is
 * not one access to the chip. The ONLY thing that changes is that writing the list there
 * costs ~6.9 ms per frame — measured: period 20097 us against 13200 of bus.
 *
 * So that gap is reproduced WITHOUT PSRAM. If it collapses just the same, the PSRAM is
 * innocent and the cause is the gap between frames; if it draws, the gap is innocent and we
 * go back to the chip. One image, one reading, and a whole branch closed.
 *
 *     make uvm2 UVM2_DELAY_US=6900
 */
#ifdef UVM2_DELAY_US
static void artificial_delay(void)
{
    const uint32_t t0 = uvm2_now_us();
    while ((uvm2_now_us() - t0) < (uint32_t)UVM2_DELAY_US) { }
}
#endif

#ifdef UVM2_INPUT_COUNT
/* DIAGNOSTIC: how many drawing calls go INTO the SDK, against the ramps that come OUT. It is
 * the only way to know whether a stroke is split BEFORE or AFTER uvm2_draw. It is published in
 * `recals`, which reads 0 in these games, so the report format does not have to change. */
extern unsigned uvm2_input_count;
#endif

#if defined(UVM2_DUAL_CORE) && defined(UVM2_REPLAY_LAST)
/* Whether uvm2_frame_begin would return at once: the executor is done with the buffer the
 * next frame fills. For a caller on core 1 itself (a worker, uvm2_core1.c), which must not
 * spin in uvm2_frame_begin: what it waits for is the pass core 1 is in. */
int uvm2_frame_can_begin(void)
{
    __asm volatile ("dmb" ::: "memory");
    return (int32_t)(uvm2_frame_done - (s_frame_no - UVM2_NBUF)) >= 0;
}
/* Whether closing the open frame now would not wait: a caller that publishes through
 * SYS_WAIT_RECAL (sdk_rp2350.c's v_WaitRecal) gets the next frame opened at once, so what it
 * needs is the buffer of the frame after this one -- MGS's drawing on this core (uvm2_render.c). */
int uvm2_frame_can_publish(void)
{
    __asm volatile ("dmb" ::: "memory");
    return (int32_t)(uvm2_frame_done - (s_frame_no + 1u - UVM2_NBUF)) >= 0;
}
#endif

void uvm2_frame_begin(void)
{
#if defined(UVM2_DUAL_CORE) && defined(UVM2_REPLAY_LAST)
    /* THE WAIT FOR THE BUFFER, HERE AND NOT RIGHT AFTER PUBLISHING. The buffer about to be
     * filled (frame s_frame_no) last held frame s_frame_no - 2; the executor must be done
     * with it. uvm2_frame_end used to wait for that the moment it published, which is the
     * same thing for a caller that opens the next frame at once. The point is the caller
     * that does NOT: a BIOS can open the frame lazily, at the game's first drawing call
     * (the debug cart's uvm2c.rs), so the wait lands when the buffer is really needed.
     *
     * That is what makes UVM2_REPLAY_LAST affordable. While no new list comes, the
     * executor REDRAWS the last one (uvm2_core1.c) and holds its buffer by keeping
     * uvm2_frame_done one behind; a game slower than the beam would otherwise stall here
     * for a whole redraw on every frame. A game that draws at the end of its frame (all
     * the emulated ones, SM64) reaches this long after the redraw has finished.
     *
     * The barrier pairs with the executor's: it stores frame_done then loads the request,
     * this side stored the request (uvm2_frame_end) and now loads frame_done; with a dmb
     * on both sides at least one of them sees the other. */
    __asm volatile ("dmb" ::: "memory");
    {
        uint32_t rotations = 0;
        while ((int32_t)(uvm2_frame_done - (s_frame_no - UVM2_NBUF)) < 0) { rotations++; }
        uvm2_stats.wait_spins = rotations;
    }
    __asm volatile ("dmb" ::: "memory");
#endif
#ifdef UVM2_INPUT_COUNT
    uvm2_stats.recals = uvm2_input_count;   /* the one from the frame just finished */
    uvm2_input_count = 0;
#endif
    vx_cart_refresh();       /* the sink and the timings, once for the whole frame */
    s_frame_open = 1;
    s_count = 0;
    s_cycles = 0;
    /* The colour table opens with the list; a colour still set is carried in at command 0. */
    s_colors[s_buf].n = 0;
    if (s_color_now) {
        s_colors[s_buf].m[0].cmd = 0;
        s_colors[s_buf].m[0].rgb = s_color_now;
        s_colors[s_buf].n = 1;
    }
    s_limit = UVM2_CMD_CAPACITY - UVM2_CMD_RESERVE;
    s_dropped              = 0;
    s_ramps_clamped        = 0;
    uvm2_stats.vectors     = 0;
    uvm2_stats.moves       = 0;
    uvm2_stats.ramp_cycles = 0;

    /* Re-programme the VIA and re-prime the holds, with the zero clamp still
     * asserted — see via_setup().  UVM2_NO_FRAME_SETUP goes back to priming
     * once at boot, for A/B testing. */
#ifndef UVM2_NO_FRAME_SETUP
    via_setup();
#endif

    /* Restore the intensity BEFORE releasing the clamp: set Z, then release /ZERO.
     *
     * via_setup() has just primed Z to 0, and the game will not set its own until its first
     * SET_INTENSITY. Between those two things there are commands running with the clamp
     * already released and Z at a value nobody chose.
     *
     * THE RESTORING Z IS REDUNDANT ON THE SR PATH. It was there so the beam would not
     * run with an undefined Z between releasing the clamp and the game's first
     * SET_INTENSITY; now the clamp is released by the zero block, which comes AFTER that Z,
     * so the gap it covered no longer exists. Writing it charged C306 twice per frame — ours and the game's — for the same value. */
    /* ONCE A FRAME THE Z CACHE GOES STALE, so C306 is recharged by the frame's first
     * intensity command even when nobody has changed the intensity. See the note over
     * set_z(): without this, a screen drawn at a single brightness charges the capacitor on
     * its first frame and never again, and fades away over minutes.
     *
     * BEFORE the restore below and not after it, so that on the PCR dialect — where that
     * restore already writes Z every frame — this costs nothing at all. */
    s_z_stale = 1;

    if (!BEAM_VIA_SR) set_z(s_z_last, UVM2_HOLD_DELAY);

    /* Only now release the clamp that has held the beam at centre since the
     * last frame ended.  The clamp covers the whole inter-frame gap and the
     * priming above, so no drift reaches the screen and the holds are charged
     * against a beam that is actually at zero. */
#ifndef UVM2_HOLD_ZERO
    /* THE ZERO BLOCK RELEASES THE CLAMP. The sequence is prologue -> the game's Z -> zero
     * block (which ends in PCR=CE), and there is no loose
     * PCR=CE before it. Releasing it here also had an effect nobody wanted: it left `s_pcr`
     * with the release bit set, and with that the frame's first `uvm2_draw_reset` believed it
     * was "already centred and released" and SKIPPED the whole block — i.e. the frame started
     * with no re-zero, trusting that the centre was still where the previous frame left it.
     * With the clamp asserted, that same `if` lets the block through. */
    if (!BEAM_VIA_SR) set_zero(0, 0);
#endif
    /* What the prologue left in the list: the bar frame_end measures against when deciding
     * whether there is anything to publish. */
    s_count_after_begin = s_count;
    s_cycles_after_begin = s_cycles;
}

/* PER BUFFER, not a single one: with double buffering core 0 signs the frame it has just
 * built and core 1 replays the PREVIOUS one. Comparing the two without indexing is comparing
 * different frames, which never match and say nothing. */
uint32_t uvm2_sig_written[UVM2_SLOTS], uvm2_sig_n[UVM2_SLOTS];

/* THE FRAME PERIOD IS MEASURED ON BOTH PATHS.
 *
 * It used to be at the end of uvm2_frame_end, and the DUAL-CORE path returns much earlier: so
 * in every dual-core build — i.e. in the one that actually runs — us_frame_last,
 * us_frame_min/max and slow_frames stayed at zero FOREVER. And a counter at zero reads
 * exactly like "not needed". It was pulled out here so both can call it. */
static void measure_period(void)
{
/* THE FRAME'S REAL PERIOD, in wall-clock microseconds.
 *
 * It is taken at the END, from one frame_end to the next, so it includes the one thing nobody
 * else measures: the time the game spends emulating between frames. See the us_frame_*
 * comment in uvm2_bus.h.
 *
 * The microseconds come from uvm2_now_us() (uvm2_bus.h), which is now the one place that
 * knows where they live; this file used to read TIMER0's address itself.
 *
 * The first 60 frames DO NOT count: at startup there is the ROM load, attract screens and the
 * loader itself, and that rubbish stays in the minimum and the maximum for ever. It already
 * happened once, with the statistics seeded from boot. */
{
    static uint32_t s_us_prev;
    static uint32_t s_warmup = 60;
    const uint32_t now = uvm2_now_us();

    if (s_warmup) {
        s_warmup--;
        uvm2_stats.us_frame_min = 0xFFFFFFFFu;
    } else {
        const uint32_t d = now - s_us_prev;
        uvm2_stats.us_frame_last = d;
        uvm2_stats.measured_frames++;
        if (d < uvm2_stats.us_frame_min) uvm2_stats.us_frame_min = d;
        if (d > uvm2_stats.us_frame_max) {
            uvm2_stats.us_frame_max     = d;
            uvm2_stats.vectors_at_max  = uvm2_stats.vectors_last;
            /* THE PHOTOGRAPH OF THE WORST FRAME: whose stutter it was, not only that it happened. */
            uvm2_stats.at_max_us_exec   = uvm2_stats.us_exec;
            uvm2_stats.at_max_us_input  = uvm2_stats.us_input;
            uvm2_stats.at_max_us_rest   = uvm2_stats.us_rest;
            uvm2_stats.at_max_us_wait   = uvm2_stats.us_wait;
            uvm2_stats.at_max_dropped   = uvm2_stats.dropped;
            uvm2_stats.at_max_commands  = uvm2_stats.commands;
        }
        /* THE SHAPE OF THE DISTRIBUTION, in millisecond bands. */
        {
            static const uint32_t BAND[7] = { 20500u, 21000u, 22000u, 24000u,
                                              28000u, 36000u, 52000u };
            unsigned b = 7u;
            for (unsigned i = 0; i < 7u; i++) if (d < BAND[i]) { b = i; break; }
            uvm2_stats.hist_frame[b]++;
        }
        /* AND THE RHYTHM: how many frames pass between two slow ones. A 1 Hz beat gives ~50. */
        {
            static uint32_t since_slow;
            since_slow++;
            if (d > 20500u) {
                uvm2_stats.slow_gap_last = since_slow;
                if (uvm2_stats.slow_gap_max == 0u ||
                    since_slow > uvm2_stats.slow_gap_max)
                    uvm2_stats.slow_gap_max = since_slow;
                if (uvm2_stats.slow_gap_min == 0u ||
                    since_slow < uvm2_stats.slow_gap_min)
                    uvm2_stats.slow_gap_min = since_slow;
                since_slow = 0u;
            }
        }
        if (d > 20500u) uvm2_stats.slow_frames++;
    }
    s_us_prev = now;
}
}

/* THE FRAME FILLER.
 *
 * A clean frame measures exactly 30023 cycles, and whatever is left after drawing it burns
 * with commands: ORA at +-64 alternating with the ramp OPEN (ORB=0x00 -> PB0=0, mux on
 * channel 0, PB7=0 ramp active) and ACR=0x18, which takes PB7 out of T1's hands. Measured
 * over 1061 captured frames: 246 alternations when it draws 1621 writes and 70 when it
 * draws 3348 — more drawing, less filler, and the total always 30023.
 *
 * Since it alternates in equal stretches the net displacement is zero, and the beam is
 * blanked (the SR was left at 0 and with ACR = 0x18 the mode bits are still 110, so CB2 keeps
 * the last bit). In other words: it parks the beam and keeps the integrators and the
 * capacitors alive through the gap between frames, where we sat in silence with
 * `uvm2_bus_delay`. Silence does not refresh a capacitor.
 *
 * The cycles, as measured: header 3/6/3/6/0/212 and each alternation 6/0/41.
 *
 * BUT IT DOES NOT PARK THE BEAM, and the net displacement is not zero. Found 2026-10-01 from a
 * list dumped off the console (uvm2_dump_list) and replayed in beam_sim.py once it modelled
 * /RAMP held open by Port B: the header leaves the ramp open at +64 for ~220 cycles before the
 * alternation starts, and with the mux on channel 0 the Y hold follows Port A too, so X and Y
 * move together — 3385 dark cycles, out to 24699 units along the diagonal. With the brightness
 * turned up that sweep is a corner-to-corner diagonal on every game and in the BIOS menu,
 * which the original BIOS (Minestorm) does not show: it waits between frames with the zero
 * clamp on.
 *
 * uvm2_filler_clamp = 1 runs the same filler — the same commands, cycles and audio — with the
 * clamp ON, so the integrators are held at the centre through it. 0 is the original
 * filler. Compared on a console over SWD, 2026-10-01, same brightness: with 0 the diagonal
 * is there, with 1 it is gone, nothing else changed that was seen. 1 is the default; the knob
 * stays so the next console can be compared the same way. */
volatile uint8_t uvm2_filler_clamp = 1;
/* What the filler pads to, in list cycles, measured by core 1 (uvm2_core1.c,
 * filler_cap_measure). 0 = not measured (single core, or a new refresh): the period. */
volatile uint32_t uvm2_filler_cap;

/* ONE CORE THAT DRAWS THE LIST ITSELF (the PiTrex on the first Zero). The program's time and the
 * list's add up, so a list padded to the whole period never fits: Bedlam in the Vectrex emulator,
 * 79 strokes, was padded to 29991 cycles with 6 ms of emulation before it, and went at 36 pictures
 * a second (2026-12-18). What is left of the period is known when the list closes: that is what
 * it is padded to.
 *
 * AND A PROGRAM SLOWER THAN THE TUBE NEEDS (a pace set clearly under UVM2_REDRAW_HZ) has its last
 * list drawn again in between, which is what core 1 does on the other boards (UVM2_REPLAY_LAST).
 * EVENLY: two drawings in a row and then the program's 14 ms in the dark still flickered at the
 * program's rate. So the period is cut in equal parts and each drawing starts with one: in the
 * middle of the program's work if it calls uvm2_redraw_poll, and if not, when it gets here. */
#ifdef ONE_CORE_DRAWS
#define UVM2_REDRAW_HZ 50u
static uint32_t s_end_us;                 /* when the last picture ended; redrawing, when it began */
static uint32_t s_pass_us, s_pass_cycles; /* the last pass: how fast the lists really go out */
static uint32_t s_parts = 1u;             /* drawings in a period */
static uint32_t s_part;                   /* those done in this one */
static uint32_t s_last_buf;               /* the list drawn last (s_last_len commands) */
static uint32_t s_list_us;                /* how long the last list took, whatever its length */
static uint32_t s_drawn;                  /* cycles of the list being closed, before any padding */
static uint32_t s_redraw_us;              /* spent redrawing since the last picture */
static uint32_t s_work_us;                /* the program's own time, the last period */
static uint32_t s_work_from;              /* when the program got the core back */
static int      s_keep;                   /* uvm2_redraw_keep */
static int      s_drawing;                /* a list is on the bus */
static uint32_t s_shown_us;               /* when the last drawing was due */
static uint32_t period_us(void) { return (uvm2_pacer_cycles * 2u) / 3u; }
/* recorded sound between two lists (pitrex/uvm2_gap_pitrex.c), and the clock of what is in them */
void uvm2_gap_sound_start(uint32_t us);
void uvm2_gap_sound_stop(void);
static uint32_t s_gap_from, s_gap_us;     /* when the last list ended; what the program took the last time */

static uint32_t draw_list(uint32_t buf, uint32_t n)
{
    uvm2_gap_sound_stop();
    const uint32_t t0 = uvm2_now_us();
    s_gap_us = t0 - s_gap_from;
    uvm2_color_exec = colors_of(buf);
    s_drawing = 1;
    const uint32_t cycles = uvm2_exec(s_cmds[buf], n);
    s_drawing = 0;
    s_list_us = uvm2_now_us() - t0;
    /* a list too short says nothing of the speed (uvm2_core1.c, filler_cap_measure) */
    if (cycles >= UVM2_BUS_HZ / UVM2_REDRAW_HZ / 4u) {
        s_pass_us = s_list_us; s_pass_cycles = cycles;
        const uint32_t took = (uint32_t)((uint64_t)s_list_us * (UVM2_BUS_HZ / 1000u) * 4096u / 1000u / cycles);
        uvm2_smp_stretch = took < 2048u ? 2048u : took > 8192u ? 8192u : took;
    }
    s_gap_from = t0 + s_list_us;
    return cycles;
}
/* The last list again, if its time has come. Nothing is drawn that would make the program late. */
void uvm2_redraw_poll(void)
{
    if (s_part >= s_parts) return;
    const uint32_t t0 = uvm2_now_us();
    if (t0 - s_end_us < period_us() / s_parts * s_part) return;
    (void)draw_list(s_last_buf, s_last_len);
    s_part++;
    s_redraw_us += uvm2_now_us() - t0;
    uvm2_stats.replays++;
}
/* A LONG WAIT THAT IS NOT THE PROGRAM'S: installing, the card takes tens of milliseconds at a time
 * and the tube was dark meanwhile. With this on, uvm2_frame_end only hands its picture over, and
 * the last one is drawn every period by uvm2_redraw_wait, which the card's driver calls between
 * its transfers (wifi/src/sdmux.c, sdhost.c). */
void uvm2_redraw_wait(void)
{
    if (!s_keep || s_drawing || !s_last_len) return;
    const uint32_t now = uvm2_now_us(), late = now - s_shown_us, period = period_us();
    if (late < period) return;
    s_shown_us = late < 2u * period ? s_shown_us + period : now;   /* the beat, unless it was lost */
    (void)draw_list(s_last_buf, s_last_len);
    uvm2_stats.replays++;
}
void uvm2_redraw_keep(int on)
{
    s_keep = on;
    s_parts = 1u;
    s_end_us = s_shown_us = uvm2_now_us();
}
int uvm2_redraw_keeping(void) { return s_keep; }
/* How many parts the next period has: as many as the refresh asks for and there is time for. The
 * list is taken WITHOUT its padding: padded, it filled the period and never fitted twice. A tenth
 * over is let through: the program a little slower is seen less than the tube at 30 Hz. */
#define UVM2_REDRAW_SLACK 10u
static void plan_redraws(void)
{
    const uint32_t list_us = s_pass_us ? (uint32_t)((uint64_t)s_drawn * s_pass_us / s_pass_cycles) : s_drawn * 2u / 3u;
    const uint32_t pacer = uvm2_pacer_cycles, refresh = UVM2_BUS_HZ / UVM2_REDRAW_HZ;
    s_parts = 1u; s_part = 1u;
    if (pacer < refresh + refresh / 5u || uvm2_stats.samples) return;   /* (recorded sound: never twice) */
    s_parts = (pacer + refresh - 1u) / refresh;
    while (s_parts > 1u && list_us * s_parts + s_work_us > period_us() + period_us() / UVM2_REDRAW_SLACK) s_parts--;
}
/* list cycles that the list about to be closed may be padded to */
static uint32_t one_core_room(void)
{
    if (s_parts > 1u || s_keep) return 0u;                         /* the clock keeps the pace */
    /* A FIFTIETH SHORT, which the clock waits out: padded to the last microsecond it ended some
     * tens of them late, picture after picture, and 50 a second were 49.3 (Picnic Panic). */
    const int32_t left_us = (int32_t)(s_end_us + period_us() - period_us() / 50u - uvm2_now_us());
    if (left_us <= 0) return 0u;                                   /* late: nothing to fill */
    if (!s_pass_us || (uint32_t)left_us > period_us()) return uvm2_pacer_cycles;   /* not measured yet */
    return (uint32_t)((uint64_t)(uint32_t)left_us * s_pass_cycles / s_pass_us);
}
#else
void uvm2_redraw_poll(void) { }           /* core 1 does it, or nobody needs it */
void uvm2_redraw_wait(void) { }
void uvm2_redraw_keep(int on) { (void)on; }
int  uvm2_redraw_keeping(void) { return 0; }
#endif
static void frame_filler(void)
{
    /* TO WHAT FITS, NOT TO THE NOMINAL PERIOD: core 1 measures it (uvm2_core1.c,
     * filler_cap_measure, which has the numbers). Single core, or before the first
     * measurement, it is 0 and the period rules as before. */
    const uint32_t cap = uvm2_filler_cap;
    uint32_t target = cap && cap < uvm2_pacer_cycles ? cap : uvm2_pacer_cycles;
    if (target == 0u) return;                   /* no fixed pace, no leftover */
#ifdef ONE_CORE_DRAWS
    { const uint32_t room = one_core_room(); if (room < target) target = room; }
#endif
    /* what the commands below cost (236 and 50 where a command with no gap costs one cycle) */
    const uint32_t HDR = cmd_cycles(3) + cmd_cycles(6) + cmd_cycles(3) + cmd_cycles(6)
                       + cmd_cycles(0) + cmd_cycles(212);
    const uint32_t ALT = cmd_cycles(6) + cmd_cycles(0) + cmd_cycles(41);
    if (s_cycles + HDR + ALT > target) return;  /* not even one fits: leave the silence */

    emit(UVM2_VIA_PORTA, 0x40, 3);
    emit(UVM2_VIA_PORTB, 0x00, 6);    /* channel 0, ramp open */
    const uint8_t pcr = uvm2_filler_clamp ? 0xCC : 0xCE;   /* see above */
    emit(UVM2_VIA_PCR,   pcr, 3);
    emit(UVM2_VIA_ACR,   0x18, 6);    /* PB7 out of T1's hands: PORTB drives the ramp */
    emit(UVM2_VIA_T1CL,  0xBF, 0);
    emit(UVM2_VIA_T1CH,  0x00, 212);
    /* THE BOUND IS RE-CHECKED EACH TURN, not computed once up front. It used to be
     * `n = (target - s_cycles) / ALT` with a plain `for`, which was exact while this
     * loop was the only thing emitting — and stopped being exact the moment samples
     * started going in here too, since each one adds cycles the count did not know
     * about. Asking `does another unit still fit` cannot drift. */
    unsigned n = 0;
    while (s_cycles + ALT <= target) {
        unsigned i = n++;
        smp_inject();      /* the inter-frame gap carries audio too: see smp_inject */
        emit(UVM2_VIA_PORTA, (i & 1u) ? 0x40 : 0xC0, 6);
        emit(UVM2_VIA_T1CL,  0x1F, 0);
        emit(UVM2_VIA_T1CH,  0x00, 41);
    }
    /* AND THE REMAINDER, WHICH OTHERWISE FALLS OUTSIDE. The alternations go in steps of 50
     * cycles, so fewer than 50 are always left at the end: they are closed with one more unit
     * whose gap is exactly what is missing. Without this the frame stopped at 29985 of
     * 30000 — not much, but it is the same class of mismatch we had been chasing all night. */
    uint32_t remainder = target > s_cycles ? target - s_cycles : 0u;
    /* The unit costs ORA 6+1, T1CL 0+1 and T1CH gap+1, i.e. gap + 9: the guard and the
     * subtraction are the same number. The guard used to be 7, so a remainder of 7 or 8
     * wrapped `gap` below zero and the T1CH went out saturated at 4095 — a frame ~2.7 ms
     * long. Found on the host (2026-10-05) when a closing-gap sweep moved a Star Wars
     * frame's remainder onto 8. */
    const uint32_t unit_fixed = cmd_cycles(6) + cmd_cycles(0) + 1u;   /* all of it but the gap */
    if (remainder >= unit_fixed) {
        const uint32_t gap = remainder - unit_fixed;
        uint32_t t1 = gap > 10u ? gap - 10u : 1u;   /* the gap is t1 + 10 */
        if (t1 > 255u) t1 = 255u;
        emit(UVM2_VIA_PORTA, (n & 1u) ? 0x40 : 0xC0, 6);
        emit(UVM2_VIA_T1CL,  (uint8_t)t1, 0);
        emit(UVM2_VIA_T1CH,  0x00, gap);
        n++;
    }
    /* The caches, with the last thing that really went out. via_setup restores the ACR and
     * the PCR in the next frame. */
    s_porta = (uint8_t)((n & 1u) ? 0x40 : 0xC0); s_porta_stale = 0;
    s_portb = 0x00; s_pcr = pcr;
    uvm2_draw_invalidate();
}

void uvm2_frame_end(void)
{
    uint32_t cycles = 0;
#ifdef UVM2_PITREX
    /* The four buttons held: back to the PiTrex menu, if it started this image
     * (pitrex/uvm2_pitrex_main.c). The cartridges' way out is their reset button, below. */
    { extern void uvm2_pitrex_menu_poll(void); uvm2_pitrex_menu_poll(); }
#endif
#if UVM2_RESET_WATCH
    /* One press of the console's reset button: the game starts again from here, the game's
     * core putting its globals back (uvm2_core1.c, reset_poll). */
    { extern void uvm2_restart_if_asked(void); uvm2_restart_if_asked(); }
    /* AND WHILE IT IS WAITING TO KNOW whether a second press follows (one restarts the game,
     * two go to the UVMC2's menu: up to UVM2_RESET_DOUBLE_US), the game is not shown going
     * on — its frame is dropped and the screen says what is happening. The text is
     * uvm2_print_text's (a re-zero per glyph: nothing to calibrate first), nine letters at
     * scale 5, 7*5/2 = 17 units each, centred. */
    {
        extern volatile uint32_t uvm2_restart_pending;
        extern void uvm2_print_text(int x, int y, const char *str, int scale, int intensity);
        if (uvm2_restart_pending) {
            uvm2_list_clear_frame();
            uvm2_print_text(-(9 * ((7 * 5) >> 1)) / 2, 8, "RESETTING", 5, 100);
        }
    }
#endif

    /* DO NOT PUBLISH AN EMPTY FRAME.
     *
     * A game can close its picture before the loop gets here — the Major Havoc port publishes
     * on every avg_mgo, which is where a picture really ends — and then this call finds the
     * list freshly opened, with the prologue and nothing else. Publishing it is a BLACK FRAME
     * interleaved, i.e. flicker of the worst kind.
     *
     * If nobody has put ANYTHING into the list since `uvm2_frame_begin`, there is nothing to
     * show: return without touching the beam, which the previous publish already clamped.
     *
     * IT LOOKS AT THE LIST, NOT AT THE GEOMETRY COUNTERS. The first version asked about
     * `vectors`/`moves`, which is a SYMPTOM and not the thing: a bench that emits raw commands
     * touches neither, so all its frames looked empty and none was published — core 1 was left
     * with nothing to draw and `uvm2_frame_request` stayed at zero. */
    if (s_count <= s_count_after_begin) return;

#ifndef UVM2_BIOS
    /* THE DIAGNOSTICS HUD (uvm2_hud.c), if it is on: a few lines of text at the end of the
     * game's frame, before the close and the filler, so the frame still blanks, re-zeroes
     * and pads to the pace exactly as without it. Off, it only counts the combo. */
    uvm2_hud_frame();
#endif
#ifdef UVM2_USB_MONITOR
    /* the USB debug monitor (uvm2_monitor.c): its line in the corner, then its work */
    { extern void uvm2_monitor_frame(void); uvm2_monitor_frame(); }
#endif

    /* BLANK EXPLICITLY, do not assume it. This used to say "blanked already (every lit
     * segment restores the PCR)", which is an ASSUMPTION: it only holds if the frame ended on
     * a lit segment. A frame with no drawing, or one that ends on a move, or on text, leaves
     * here with the beam however it was. So every frame closes with an explicit blank. It
     * costs one command. */
    s_pcr = (uint8_t)(s_pcr & ~UVM2_PCR_BLANK_OFF);
    s_limit = UVM2_CMD_CAPACITY;   /* the close ALWAYS fits, see UVM2_CMD_RESERVE */
    /* AND IF THE LIST FILLED UP, THE BOOKS ARE NOT THE BEAM: the command that blanked it may be
     * one of those dropped, with s_beam_on already 0. The close then skipped its blank, and the
     * next frame's first jump crossed the screen lit (the PiTrex menu, 2026-12-18: the opening
     * logo growing past the screen, then a line from the centre to the WiFi icon). */
    if (s_dropped) s_beam_on = 1;
    /* THE BLANK GOES BEFORE THE PCR. The frame close is `T1CH+29 SR=00+14`, and we used to
     * put the PCR in the middle: with the PCR in front, the last
     * command emitted was no longer the stroke's T1CH and `extend_stroke_t1ch` could not close
     * it, so the last stroke of EVERY frame came out 18 cycles short. */
    beam_off_and_wait_h(14u);
    emit(UVM2_VIA_PCR, s_pcr, 0);

    /* RECALIBRATE, with the beam already blanked and before clamping. It is where the BIOS
     * has it: `Recalibrate` is the last thing `Wait_Recal` does, i.e. frame-CLOSE work. See
     * the uvm2_recalibrate block.
     *
     * WITH FRAME_CLOSE IT IS NOT NEEDED. The whole frame close is `T1CH+29 SR=00+14` — one
     * write — and it never sweeps to the rails. That is affordable because the zero block runs
     * about 12 times PER FRAME re-priming C305 (the zero reference) with the calibrated
     * offset, which is what the sweep was there to restore.
     *
     * It is turned off along with the rest of that close (UVM2_FRAME_CLOSE=0 brings both
     * back), and the symptom to watch for if we ever have to return is the usual one: the
     * drawing drifting out of place frame after frame. */
#ifndef UVM2_NO_RECALIBRATE
    if (!FRAME_CLOSE) uvm2_recalibrate();
#endif

    /* And NOW clamp the beam at the centre: a stopped integrator drifts, and a drifting beam
     * is a bright dot burnt into the middle of the screen. */
    set_zero(1, UVM2_ZERO_BASE + s_scale / 4u);
    s_pos_x = 0;
    s_pos_y = 0;
    s_stage_owed = 1;

    /* AND THE FRAME'S LEFTOVER IS SPENT with commands, not in silence. */
#ifdef ONE_CORE_DRAWS
    s_drawn = s_cycles;
#endif
    if (FRAME_FILLER) frame_filler();

    /* THE AUDIO CLOCK CLOSES WITH THE LIST, and here — before the dual-core fork —
     * because it is the only point both paths go through with `s_cycles` final. It
     * tells the sequencer how long the whole frame measured, so whatever did not
     * fit at the end of this list is charged at the start of the next and the
     * sample does not slow down at every boundary.
     *
     * IT GOES AFTER COPYING THE COUNT INTO THE STATS: `uvm2_smp_frame` zeroes it
     * for the coming frame, and a counter read after it was reset is a zero that
     * looks like a diagnosis. */
    uvm2_stats.samples = uvm2_smp_injected;
    uvm2_smp_frame(s_cycles);

#ifdef UVM2_DUAL_CORE
    /* Hand the finished list to core 1 and go straight back to the game.  The
     * replay, the input, the audio and the 50 Hz pacing all happen over there
     * now (uvm2_core1.c), so the game's next frame of logic overlaps the beam
     * still drawing this one. */
    /* A CHECKSUM AT BOTH ENDS, so nothing has to be guessed.
     *
     * With the list in PSRAM the drawing collapses into an x=y diagonal, and the list is
     * correct in content and in timings (7.6 bus cycles per command, the same ratio as the
     * version that draws correctly). Two opposite causes remain: that what core 1 READS is not
     * what core 0 WROTE — coherence — or that the data is fine and the problem is when it
     * arrives. Here what was written is signed; in uvm2_core1.c what is read is signed just
     * before replaying it. If the signatures match, coherence is ruled out once and for
     * all. */
    {
        /* THROUGH THE UNCACHED ALIAS. Signing through the normal window reads the XIP cache,
         * which has just been written: the signature ALWAYS comes out right and says nothing
         * about the chip. That is 16 KB of cache against a list of 64-128 KB, so most of what
         * is replayed afterwards comes from the PSRAM and can be something else. That
         * confusion already invalidated a whole test here, and the loader's before it.
         * (No translation needed: the list already lives in the uncached alias.) */
        const volatile uint8_t *list = (const volatile uint8_t *)&s_cmds[s_buf][0];
        uint32_t h = 2166136261u;
        for (uint32_t i = 0; i < s_count * 3u; i++) { h ^= list[i]; h *= 16777619u; }
        uvm2_sig_written[UVM2_SLOT(s_buf)] = h;
        uvm2_sig_n[UVM2_SLOT(s_buf)]       = s_count;
#ifdef UVM2_CMDS_IN_PSRAM
        /* THE SAME SUM, BOTH SIDES. `h` is what the CHIP hands back on re-reading the list
         * through the uncached alias; uvm2_sig_emitted is what emit() asked to be written. If
         * they do not match, the writes do not hold up with the stream, the DMA and the bus
         * running — which is the only difference between the psramrw test (ZERO failures,
         * machine silent) and the game (which collapses). */
        uvm2_sig_reread = h;
        uvm2_sig_laps++;
        if (h != uvm2_sig_emitted) uvm2_sig_bad++;
#endif
    }

    /* THE FRAME'S BOUNDING BOX, AND ITS JUMP RELATIVE TO THE PREVIOUS ONE.
     *
     * What is seen on the console during the flicker is "the logo gets bigger for an
     * instant". If a frame is drawn at a different SCALE its box jumps, and no counting metric
     * sees that — not the commands, not the strokes, not the cycles.
     *
     * It is measured HERE, over the COMPLETE frame just built. It cannot be done in the
     * emulator: its 20 ms slot cuts our 28 ms frames and produces x3 jumps that are its own,
     * not the game's. */
    {
        const int32_t w = s_box_x1 - s_box_x0, h = s_box_y1 - s_box_y0;
        uvm2_stats.box_w = (uint32_t)(w > 0 ? w : 0);
        uvm2_stats.box_h = (uint32_t)(h > 0 ? h : 0);
        if (s_box_w_prev > 0 && w > 0) {
            /* ratio in hundredths against the previous frame; 100 = same width */
            uint32_t r = (uint32_t)(((int64_t)w * 100) / s_box_w_prev);
            uvm2_stats.box_ratio_last = r;
            if (r > uvm2_stats.box_ratio_max) uvm2_stats.box_ratio_max = r;
            if (uvm2_stats.box_ratio_min == 0u || r < uvm2_stats.box_ratio_min)
                uvm2_stats.box_ratio_min = r;
            if (r > 115u || r < 87u) {
                uvm2_stats.jump_box++;
                /* THE SURROUNDING RATIOS, to see the SHAPE of the jump: a fault goes up and
                 * COMES BACK on the next frame; an animation goes up and STAYS. Without this a
                 * counter cannot tell a defect from a legitimate zoom. The four ratios from
                 * the jump onwards are kept, for the last 6 jumps. */
                s_peak_n = 4u;
                s_peak_i = (s_peak_i + 1u) % 6u;
                uvm2_stats.box_peak[s_peak_i][0] = r;
                uvm2_stats.box_peak[s_peak_i][1] = 0;
                uvm2_stats.box_peak[s_peak_i][2] = 0;
                uvm2_stats.box_peak[s_peak_i][3] = 0;
                s_peak_k = 1u;
            } else if (s_peak_n && s_peak_k < 4u) {
                uvm2_stats.box_peak[s_peak_i][s_peak_k++] = r;
                if (s_peak_k >= 4u) s_peak_n = 0u;
            }
        }
        s_box_w_prev = w;
        s_box_x0 = s_box_y0 = 32767; s_box_x1 = s_box_y1 = -32768;
    }
    /* The avg_mgo firing distribution of the frame being closed. >1 = duplicated geometry. */
    {
        uint32_t m = uvm2_stats.mgo_per_frame;
        uvm2_stats.mgo_hist[m < 3u ? m : 3u]++;
        uvm2_stats.mgo_per_frame = 0;
    }
    s_len[s_buf]        = s_count;
    s_cycles_pub[s_buf] = s_cycles;
    s_frame_open        = 0;
    uvm2_stats.commands = s_count;
    uvm2_stats.dropped  = s_dropped;
    uvm2_stats.ramps_clamped = s_ramps_clamped;

    uvm2_stats.vectors_last     = uvm2_stats.vectors;
    uvm2_stats.moves_last       = uvm2_stats.moves;
    uvm2_stats.ramp_cycles_last = uvm2_stats.ramp_cycles;

    s_count = 0;
#ifdef UVM2_CMDS_IN_PSRAM
    uvm2_sig_emitted = 2166136261u;
#endif
    s_frames++;
#ifdef UVM2_CMDS_IN_PSRAM
    uvm2_sig_emitted = 2166136261u;
#endif

    __asm volatile ("dmb" ::: "memory");   /* the buffer and its length, then the flag */
    uvm2_frame_request = s_frame_no;

    /* Next we fill the OTHER buffer, which core 1 last replayed for frame n-1.
     * Block until it has finished with it — this is the only place core 0 ever
     * waits, and it waits at most one frame. */
    /* WHO RULES, THE BEAM OR THE LOGIC? This is core 0's only wait, and its duration says so
     * unambiguously: if it waits a lot, core 1 is tight and the beam rules; if it waits for
     * nothing, core 1 is idle and the game's logic rules. Spins are counted, not time: only a
     * comparison is needed. */
#ifndef UVM2_REPLAY_LAST
    {
        uint32_t rotations = 0;
        while ((int32_t)(uvm2_frame_done - (s_frame_no - (UVM2_NBUF - 1u))) < 0) { rotations++; }
        uvm2_stats.wait_spins = rotations;
    }
#endif
    /* With UVM2_REPLAY_LAST that wait is at the top of uvm2_frame_begin instead: see there. */

    s_frame_no++;
    s_buf = s_frame_no % UVM2_NBUF;
    (void)cycles;
    measure_period();
    return;
#else
    /* SINGLE CORE: THE LIST GOES OUT AS ONE DMA AND THIS CORE CARRIES ON. Previously uvm2_exec
     * did not return until the bus had nearly finished drawing the frame (batches of 64 words
     * waiting on the previous DMA), so building and drawing ran in series on the same core:
     * on our own cartridge's BIOS, 40 fps with a 20 ms list. Now: (1) the whole list is
     * accumulated; (2) we wait for the bus to finish with the PREVIOUS one; (3) the
     * uvm2_frame_gap hook, with the bus free, is where the BIOS reads the controllers and
     * drains the PSG (what core 1 does between lists on the UVM2); (4) the pacer step; (5) it
     * is fired and we return: the next frame is built while this one goes out. */
#if defined(UVM2_PIO_STREAM) && !defined(UVM2_HOST)
    vbus_list_begin();
#endif
#ifdef UVM2_CMDS_STAGE_SRAM
    /* CONTROL, in single core too. The copy lived ONLY in uvm2_core1.c, which is not compiled
     * without dual core — so the knob did nothing and a whole test went into comparing an
     * image with itself. Here the list lives in PSRAM but is replayed from SRAM, without one
     * access to the external chip while drawing and with no other core writing behind it. */
    {
        static uint8_t s_stage[UVM2_CMD_CAPACITY * 3u];
        for (uint32_t i = 0; i < s_count * 3u && i < UVM2_CMD_CAPACITY * 3u; i++)
            s_stage[i] = s_cmds[s_buf][i];
#ifdef UVM2_CMDS_IN_PSRAM
        /* THE LAST UNCHECKED LINK. We already know emit() -> PSRAM arrives intact (4890 of
         * 4891 frames). What is missing is PSRAM -> copy, which is what actually feeds the
         * executor in this image. If the copy does not match what was emitted, reading the
         * chip is what breaks even though the write is good — and that is a different
         * fault. */
        {
            uint32_t h = 2166136261u;
            for (uint32_t i = 0; i < s_count * 3u; i++) { h ^= s_stage[i]; h *= 16777619u; }
            uvm2_sig_copy = h;
            uvm2_sig_copy_laps++;
            if (h != uvm2_sig_emitted) uvm2_sig_copy_bad++;
        }
#endif
        uvm2_color_exec = colors_of(s_buf);
        cycles = uvm2_exec(s_stage, s_count);
    }
#else
    uvm2_color_exec = colors_of(s_buf);
#ifdef ONE_CORE_DRAWS
    if (s_keep) {
        s_last_buf = s_buf;
        s_last_len = s_count;
        s_buf ^= 1u;
        cycles = s_drawn;
        uvm2_redraw_wait();
    } else {
        const uint32_t now = uvm2_now_us();
        s_work_us = now - s_work_from - s_redraw_us;
        s_redraw_us = 0;
        if (s_parts > 1u) {
            /* the drawings still owed to this period, then the start of the next */
            while ((int32_t)(s_end_us + period_us() - uvm2_now_us()) > (int32_t)(s_part < s_parts ? s_list_us : 0u)) uvm2_redraw_poll();
            while ((int32_t)(s_end_us + period_us() - uvm2_now_us()) > 0) { }
        }
        const int redrawing = s_parts > 1u;
        const uint32_t start = uvm2_now_us();
        cycles = draw_list(s_buf, s_count);
        uvm2_gap_sound_start(s_gap_us);
        s_last_buf = s_buf;
        s_last_len = s_count;
        s_buf ^= 1u;
        plan_redraws();
        if (redrawing) {                  /* started on time: the beat is kept; late: from now */
            const uint32_t due = s_end_us + period_us();
            if (start - due < period_us() / UVM2_REDRAW_SLACK) s_end_us = due;
            else { s_end_us = start; uvm2_stats.overrun++; }
        } else if (s_parts > 1u) s_end_us = start;
    }
#else
    cycles = uvm2_exec(s_cmds[s_buf], s_count);
#endif
#endif
#if defined(UVM2_PIO_STREAM) && !defined(UVM2_HOST)
    vbus_list_end();
    vbus_list_wait();      /* the PREVIOUS frame has finished on the bus */
    uvm2_frame_gap();      /* with the bus free: controllers, PSG (the BIOS defines it) */
#endif

    uvm2_stats.commands   = s_count;
    s_last_len            = s_count;
    s_frame_open          = 0;
    uvm2_stats.bus_cycles = cycles;
    uvm2_stats.dropped    = s_dropped;
    uvm2_stats.ramps_clamped = s_ramps_clamped;
#endif

    /* Freeze this frame's per-frame counters where a debugger can still read them
     * once uvm2_frame_begin has cleared the live ones. */
    uvm2_stats.vectors_last     = uvm2_stats.vectors;
    uvm2_stats.moves_last       = uvm2_stats.moves;
    uvm2_stats.ramp_cycles_last = uvm2_stats.ramp_cycles;

    s_count = 0;
#ifdef UVM2_CMDS_IN_PSRAM
    uvm2_sig_emitted = 2166136261u;
#endif
    s_frames++;
#ifdef UVM2_CMDS_IN_PSRAM
    uvm2_sig_emitted = 2166136261u;
#endif

    /* Lock the frame to the Vectrex clock rather than to an RP2350 timer:
     * 1.5 MHz / 50 Hz = 30000 bus cycles exactly.  The clamp stays asserted
     * through the wait; uvm2_frame_begin() releases it. */
    /* THE LOCK, AT RUN TIME. It used to be `#if UVM2_HZ`, i.e. one flash per value to answer
     * a question that takes seconds.
     *
     * AND THE QUESTION MATTERS. Observed on the console on 2026-08-24 over the grid, with the
     * geometry STILL: raising X_SETTLE — which only changes TIMINGS — makes the shimmer
     * FASTER. That is not shimmer, it is a BEAT: the picture is redrawn at F and something
     * periodic happens at a fixed G, and what you see moving is |F - G|. The suspect for G is
     * the mains at 50 Hz on the power supply and the deflection amplifier — which also fits
     * with it being almost entirely horizontal, because the ripple does not couple equally
     * into both axes.
     *
     * If that is it, LOCKING the drawing to 50 Hz leaves the ripple in the same phase every
     * frame and the displacement goes from moving to being a fixed bias, i.e. invisible. With
     * the lock on you also have to make sure the drawing FITS: a frame that overruns loses the
     * lock and lasts 40 ms, and alternating 20 and 40 ms shimmers by another route.
     *
     * 0 = free (Asteroids). != 0 = locked to that period in bus cycles. */
    s_draw_cycles = cycles;              /* how long it took to DRAW, without the filler */
#if defined(UVM2_HOST)
    /* No TIMER0 in the host harness: the old padding, by list cycles. */
    if (uvm2_pacer_cycles == 0) {
        s_frame_cycles = cycles;
    } else if (cycles < uvm2_pacer_cycles) {
        uvm2_bus_delay(uvm2_pacer_cycles - cycles);
        s_frame_cycles = uvm2_pacer_cycles;
    } else {
        uvm2_stats.overrun++;
        s_frame_cycles = cycles;
    }
#else
    /* THE PADDING IS MEASURED AGAINST THE CLOCK, NOT AGAINST THE LIST. Padding
     * `pacer - cycles` assumes that between one frame's end and the next only the list has
     * happened, and that is true when core 1 replays it in a loop (the .um2, which does not
     * come through here) and false in single core: our own cartridge's BIOS builds the list,
     * reads the controllers and services svc BETWEEN frames, and all of that was being added
     * to the period. Measured over SWD in its menu: the list padded to exactly 30000 cycles
     * and frames from 20.5 to 26.5 ms (40-48 fps, no lock, and the mains beat was visible).
     * Here the target is "the previous frame ended at T, this one ends at T + period":
     * whatever is left is waited out with TIMER0, and if we have already overshot it is a real
     * overrun and it re-locks from now. */
    {
#ifndef ONE_CORE_DRAWS
        static uint32_t s_end_us;
#endif
        const uint32_t now = uvm2_now_us();   /* the board's microseconds: uvm2_bus.h */
#ifdef ONE_CORE_DRAWS
        if (s_parts > 1u || s_keep) s_frame_cycles = uvm2_pacer_cycles;      /* kept above */
        else
#endif
        if (uvm2_pacer_cycles == 0) {
            s_frame_cycles = cycles;
            s_end_us = now;
        } else {
            const uint32_t period_us = (uvm2_pacer_cycles * 2u) / 3u;   /* 1.5 MHz bus */
            const uint32_t target = s_end_us + period_us;
            const int32_t remaining = (int32_t)(target - now);
            if (remaining > 0 && (uint32_t)remaining <= period_us) {
                while ((int32_t)(target - uvm2_now_us()) > 0) { }
                s_frame_cycles = uvm2_pacer_cycles;
                s_end_us = target;
            } else {
                uvm2_stats.overrun++;
                s_frame_cycles = cycles;
                s_end_us = now;
            }
        }
    }
#if defined(UVM2_PIO_STREAM)
    vbus_list_fire();     /* and this core carries on: the frame goes out by DMA */
#endif
#endif

#ifdef ONE_CORE_DRAWS
    s_work_from = uvm2_now_us();
#endif
    measure_period();

#ifdef UVM2_DELAY_US
    artificial_delay();
#endif
}

#ifdef UVM2_DELAY_US
/* At the end of the frame close, which is where the cost of writing to PSRAM lands. */
#endif

uint32_t uvm2_frame_bus_cycles(void) { return s_frame_cycles; }

uint32_t uvm2_frame_count(void) { return s_frames; }

/* THE LAST CLOSED FRAME'S LIST, for uvm2_dump_list (uvm2_dump.c). Core 0 only.
 *
 * DUAL CORE: BY FRAME NUMBER, NOT BY LENGTH. The debug cartridge's RTT dump picks "the longer
 * of the two buffers" because it runs inside the BIOS without knowing whether the image is
 * single or dual core. Here that choice would be WRONG: the other buffer keeps the length of
 * the frame before last while core 0 is REWRITING it with the frame being built, so the
 * longer one can be a torn list. The buffer just published is frame s_frame_no - 1, and core
 * 0 — the only writer of either buffer, and the caller — is writing the other one, so this one
 * cannot change under the reader.
 *
 * AND IT WAITS FOR CORE 1 TO FINISH REPLAYING IT, as frame_end does (at most one frame).
 * Reading the list while core 1 converts it for the stream is a second reader on the same
 * memory — in PSRAM, a second master on the QMI — and that is timing taken from the bus
 * replay. After the wait core 1 sits in its idle path (inputs, the gap hook) until the next
 * frame is published, which cannot happen while core 0 is in here.
 *
 * SINGLE CORE (benches, host tools): one buffer, valid only between uvm2_frame_end and the
 * next uvm2_frame_begin; with a frame open the answer is 0 commands, never a mix. */
const uint8_t *uvm2_last_list(uint32_t *n, uint32_t *which)
{
#ifdef UVM2_DUAL_CORE
    const uint32_t f = s_frame_no - 1u;           /* 0 = nothing published yet */
    *which = UVM2_SLOT(f);
    if (f == 0u) { *n = 0; return 0; }
    while ((int32_t)(uvm2_frame_done - f) < 0) { }
    __asm volatile ("dmb" ::: "memory");
    *n = s_len[UVM2_SLOT(f)];
    return s_cmds[UVM2_SLOT(f)];
#else
#ifdef ONE_CORE_DRAWS
    *which = s_last_buf;
    *n = s_frames == 0u ? 0u : s_last_len;
    return s_cmds[s_last_buf];
#else
    *which = 0;
    *n = (s_frame_open || s_frames == 0u) ? 0u : s_last_len;
    return s_cmds[0];
#endif
#endif
}

/* ── SMOOTH STROKES: uvm2_draw_curve (see uvm2_draw.h) ───────────────────────────────────
 *
 * A polyline drawn as ONE ramp that never stops: each piece's velocity is written while the
 * previous piece is still moving, so the integrators round every corner. Measured on the
 * console with a test screen of circles drawn three ways (2026-12-11), on a PiTrex ONLY.
 *
 * A PIECE is: ORA=Y, the S&H sampling (MUX), ORB, ORA=X, T1CL, T1CH, and CURVE_WAIT cycles to
 * the next piece -- before the ramp runs out. Every piece therefore takes the same bus time P
 * (what those commands cost), and a piece's length IS the beam's speed.
 *
 * WHAT A MID-RAMP UPDATE DOES, AND THE CORRECTIONS (each measured on the console):
 *  - Y switches when the S&H samples, s = sample-to-ORA=X cycles before X does: over piece j
 *    Y travels  vy'_j (P - s) + vy'_{j+1} s,  which has to be vy_j P. Solved backwards; the
 *    factor s/(P-s) is ~0.3, so a lookahead of CURVE_LOOK pieces is exact to 1e-5 and no
 *    array of the whole curve is needed (SRAM is tight on the cartridges).
 *  - X takes the DAC directly: between ORA=Y and ORA=X (w cycles) it integrates the NEXT
 *    piece's Y. Over piece j X travels  vx'_j (P - w) + vy'_{j+1} w,  which has to be vx_j P.
 *  - Each update also pushes X a fixed amount, growing with the number of updates and not with
 *    speed or size; uvm2_curve_kick takes it back (DAC units x cycles; 56..64 closed a circle
 *    on the PiTrex by eye). A DAC sign change overshoots ~0.6 V for ~1.7 us, about a third of
 *    it; the rest is not explained.
 * With short pieces (~17 cycles) a circle came out round, smooth and closed; with long ones
 * the same corrections left a notch at every vertex. Hence the fixed, short piece.
 *
 * NOT MEASURED ON THE CARTRIDGES, where a bus write costs other cycles (UVM2_CMD_MIN_CYCLES)
 * and the window is made of bus writes. It ignores uvm2_draw_set_scale (the ramp model's 160,
 * as vectrex-draw) and honours the rotation and the stage. */
#define CURVE_SCALE 160.0f     /* vectrex-draw's default; the live DRAW_SCALE is used */
/* THE S&H's EXTRA SAMPLING, cycles beyond its write. 0 on the PiTrex, where Y was the same size at
 * 0..16 -- a write there costs 2 bus cycles, so the S&H gets 2. On the UVMC2 a write costs ONE:
 * the S&H is connected for a single cycle, and its first curve showed a stadium starting with a
 * hook and closing low (2026-12-11) -- Y lagging its own value. A knob until measured. */
#ifdef UVM2_PITREX
volatile uint32_t uvm2_curve_mux = 0u;
#else   /* the UVMC2: 2 took the hook off its curves' start (2026-12-11) */
volatile uint32_t uvm2_curve_mux = 2u;
#endif
#define CURVE_MUX   uvm2_curve_mux
/* CYCLES AFTER THE MUX IS SWITCHED OFF, before ORA=X. 0 on every board, as measured until now.
 * On the UVMC2 (2026-12-16) the scope showed Y integrating the same DAC as X along a whole curve
 * -- the S&H left connected, as if the mux-off write (0x81, straight before ORA=X) did not land
 * where it should; the known stray ORB write that leaves DDRB at 0x81 (uvm2_input.c) is that same
 * value. A knob to test it: a gap there that changes the picture says the write was misplaced. */
volatile uint32_t uvm2_curve_muxoff = 0u;
#define CURVE_MUXOFF uvm2_curve_muxoff
/* DDRB REWRITTEN DURING A CURVE, to test (2026-12-16, UVMC2): a stray ORB write that lands in
 * DDRB leaves it 0x81 (uvm2_input.c) -- PB1/PB2, the mux's channel select, inputs and floating,
 * so the Y S&H is never selected again and Y keeps one speed while X follows the curve: the
 * diagonals the scope showed. 0: never. 1: once at each curve's start. 2: also after every
 * piece's T1CH, inside the wait that is there anyway (the piece's time does not change). */
volatile int32_t uvm2_curve_ddrb;
#define CURVE_WAIT  6u         /* cycles after T1CH to the next piece: the ramp never stops */
#define CURVE_LOOK  10         /* pieces of lookahead for Y's backward solution */
/* BLANK, AND WAIT FOR IT. The SR takes 8 cycles to shift the blank out, and the SDK leaves 12
 * after SR=00 before the clamp (UVM2_SR_A_PCR, measured). The first version left 8: the
 * re-zero began with the beam still lit, a line from every curve to the centre (Bad Apple on
 * the UVMC2, 2026-12-11). 40 there took the lines away on the console; the same is waited
 * before the jump to a curve's start. */
#ifndef UVM2_CURVE_BLANK
#define UVM2_CURVE_BLANK 40u
#endif

void vx_t1cl_forget(void);                    /* vectrex-draw: T1CL is written here */
/* KICK IS THE PITREX'S. 56 was measured there (each mid-ramp update pushed X a fixed amount;
 * a DAC sign change overshoots, ~1/3 of it). On the UVMC2 it was never measured, and there it
 * pushed every curve to the right: the encaje example's wave ended ~12 units past the line it
 * meets, in the emulator (which has no such push) and on the console (2026-12-11). 0 there. */
#ifndef UVM2_CURVE_KICK
#  ifdef UVM2_PITREX
#    define UVM2_CURVE_KICK 0.f      /* 0 since uvm2_curve_cross (2026-12-14): the "fixed push" was
                                       * the DAC's zero crossing, which does not follow the piece --
                                       * 57 (with WIN, ABS, LEAK and an X gain) fitted figures drawn
                                       * one way round and broke them drawn the other, and all of it
                                       * was measured before the .bss fix (uvm2_pitrex_main.c) with
                                       * knobs left on from earlier runs */
#  else            /* the UVMC2, with a camera on examples/encaje (2026-12-11); the debug
                    * cartridge (UVM2_BIOS) takes the same until it is measured */
#    define UVM2_CURVE_KICK 32.0f
#  endif
#endif
volatile float uvm2_curve_kick = UVM2_CURVE_KICK;
/* 1: the kick goes along the piece's own X direction (its share of the piece's length, with its
 * sign): none on a vertical piece, backwards on a leftward one. 0: always +X, as it was -- on a
 * vertical leg that pushed the beam ~0.6 units right (curvecal's list, integrated, 2026-12-13).
 * Under test. */
volatile int32_t uvm2_curve_kick_dir;
#ifdef UVM2_PITREX
#  define UVM2_CURVE_CROSS 0.79f   /* the second console, 2026-12-15, with xgain 2.6 and xneg
                                    * 4.6: see below and uvm2_curve_xneg */
#else                              /* the UVMC2: not measured */
#  define UVM2_CURVE_CROSS 0.f
#endif
/* uvm2_curve_cross: units of X lost, towards -X, each time a curve's DAC code changes sign inside
 * a piece (see curve_draw_one). Measured per console: curvecal's circle drawn with this 0 (its
 * X gap over the crossings in its command list), or its bend (tools/cruce.py). With the crossings
 * counted on the code written, 0.86 closed circles of radius 25, 50 and 80 to within +0.4,
 * -0.5 and +1.6 units (0.84: -0.9, -1.5, -1.6); with the last piece corrected too
 * (uvm2_curve_cross_end), 0.84 closed a circle of radius 30 in X to within 0.4 starting up, left
 * or down (scope at 200 mV/div, the curve against its own start), and ENCAJE's tunnel by eye. */
/* 0.84 was a fit of three things at once: this loss, X's gain short by 2.6% (uvm2_curve_xgain)
 * and negative codes moving 4.6% more than positive ones (uvm2_curve_xneg) -- why closed figures
 * wanted 0.84 to 0.86 and a straight leftward move 0.89. curvecal's straight curves (cc_line, CROSS
 * 0, 2026-12-15) lost 0.19 units a crossing per copy (4 a frame: ~0.75) whatever the codes: Y 0,
 * +-10 or +-17. With the gains taken out, 0.80 closed ENCAJE's rectangle to +0.1 and its stadium to
 * +0.1..+0.7; tunnel rings of three sizes +1.1..+1.6. 0.79 by eye on ENCAJE's largest tunnel
 * ring (0.78 past, 0.80 short), then rings 7, 8 and 9 closed to +0.1/+0.4/-0.1 on the scope.
 * THE CONSOLE DRIFTS: 40 minutes earlier, same knobs, they opened +1.4/+3.5/+7.3 (in proportion
 * to their crossings) -- a loss that changes with time, likely Q303's turn-off with temperature;
 * a constant here is right at one moment only. */
volatile float uvm2_curve_cross = UVM2_CURVE_CROSS;
/* 1: the pieces whose ramp runs out (a curve's last, a corner's) are corrected too, on their own
 * Y to X crossing. Left out on 2026-12-14, when the crossings were still counted before the
 * correction; with them counted on the code written, a circle of radius 30 starting leftwards
 * (its last piece crossing) closed in X to -0.7 with it and -1.7 without (2026-12-15). */
volatile int32_t uvm2_curve_cross_end = 1;
/* 1: the Y S&H holds the first piece's Y through the settle after the jump (see curve_draw_one).
 * On the PiTrex, settle 60: a circle of radius 30 ended -1.1 units in Y off its start after a
 * jump 55 down, -0.5 with it; -0.7 / +0.2 after one 25 down (2026-12-15). It costs nothing: the
 * settle was there already. */
volatile int32_t uvm2_curve_preload = 1;
/* 1: each piece's rounding to a whole DAC code is carried into the next (curve_draw_one) */
volatile int32_t uvm2_curve_dither = 1;
/* 1: LEAK X weighed by the piece's share along X -- all of it on a horizontal piece, none on a
 * vertical one. 0: on every piece by its position alone. A curve's last leg, vertical at x = 60,
 * leaned ~4 degrees right while a stroke's beside it stood straight (curvecal, 2026-12-13): the
 * beam does not leak that much in 5 units, the term was making up for something that goes with X
 * velocity. Under test. */
volatile int32_t uvm2_curve_leak_dir;
/* Where the window's compensation goes. While the next piece's Y is being loaded the DAC holds that
 * Y and the X integrator, still ramping, takes it too; the piece before makes up for it in its
 * X. 1: all of it ahead, in the piece before, as it was: on a vertical leg (Y large) the beam ran
 * ~1.2 units right and came back during the window -- a hooked, slanted start. 0: all of it after,
 * in the piece that follows the window; 0.5 half each. Under test (2026-12-13). */
volatile float uvm2_curve_wsplit = 1.f;
/* 1: at a curve's two ends, where the first or the last piece is steeper than 45 degrees, the
 * change of piece is made as at a corner -- the ramp runs out before the next Y is loaded -- so
 * that window has nothing leaking into X and nothing to make up for. A vertical start or end is
 * where the leak is largest (Y at its biggest) and where its making-up had nowhere to hide: a hook
 * at the start (made up ahead) or at the end (made up after), curvecal's legs, 2026-12-13.
 * 0 everywhere since 2026-12-15: it was fitted with WIN 1.5 and memory left stale (curvecal,
 * 2026-12-13), and the window it hid is now made up as every piece's (ahead/behind, and
 * uvm2_curve_cross). Off, a closed circle of radius 50 lands nearer the same circle as strokes
 * (0.17/-0.68 units against -0.66/-1.22, scope on IC303) and the beam no longer stops near
 * each end of a steep curve. */
volatile int32_t uvm2_curve_end_stop;
/* PiTrex: +12, curvecal with a camera (2026-12-13): a curve's last leg as long as a stroke's at
 * +12, ~3.5 units short at 0. The light goes through the VIA's shift register and comes late at
 * both ends, as uvm2_curve_lead found at the start. The -8 of 2026-12-11 closed ENCAJE's figures
 * while the curve ran 3.4% long in X (uvm2_curve_xgain, since measured): it was making up for
 * that. */
#ifdef UVM2_PITREX   /* 12 measured with TAIL 0; the blank counts from P + TAIL, so 12 - TAIL:
                       * 15 with TAIL -3. Left at 13 when TAIL went to -3, every closed curve
                       * showed a gap at its joint (ENCAJE's tunnel, 2026-12-15) */
#  define UVM2_CURVE_OFF 15
#else
#  define UVM2_CURVE_OFF 0
#endif
volatile int32_t uvm2_curve_off = UVM2_CURVE_OFF;
/* On a PiTrex, measured with a camera on examples/encaje's callibration figure (2026-12-12): a
 * 140-unit dome ended past the corner it should meet by ~4% of its width, right where -4% put it;
 * the cloth's whole rows stuck out on the right the same way. And lit 12 cycles ahead the curves'
 * starts lost no units (the gaps between a cloth's pieces, a rope's dashes). Elsewhere 0, unmeasured. */
/* uvm2_curve_xneg: per cent more that a NEGATIVE value on the DAC moves X than a positive one of
 * the same size, in a curve. Under test (2026-12-15): curvecal's straight 60-unit curves with no
 * crossing came out 59.3-60.5 rightward and 62.2-62.8 leftward (CROSS 0, xgain 2.6), the excess
 * following the sum of the codes rather than the number of pieces; the strokes went 60.2-60.5 both
 * ways. A negative code c is taken to move c * (1 + xneg / 100), the window's Y included. */
#ifdef UVM2_PITREX
volatile float uvm2_curve_xneg = 4.6f;   /* the second console: curvecal's lines with no crossing,
                                          * and the fit of 11 lines' travel against what the DAC
                                          * held (positive 0.00949, negative 0.00993 units a code
                                          * cycle) */
#else
volatile float uvm2_curve_xneg;
#endif
/* uvm2_curve_cross_dir 1: only a change from a negative code to a positive one loses, by twice
 * uvm2_curve_cross. Scope on PA7 against ~P7 (IC301 pin 5), 2026-12-15: Q303 turns on in ~30 ns
 * after PA7 rises, and turns off ~0.6-0.7 us after PA7 falls (storage, then the 4.7k pull-up):
 * the DAC keeps a negative sign bit that long when a code goes negative -> positive. Inside a
 * curve every crossing piece has one change each way, so counting both at half is the same; at a
 * curve's ends, where a piece has only one change, it is not. Under test. */
volatile int32_t uvm2_curve_cross_dir;
/* uvm2_curve_ycross: DAC codes added to a piece's Y when the value before it on the DAC (the piece
 * before's X) is negative and this Y is not: the Y sample-and-hold takes its value in the cycle
 * after the write, while the sign bit is still late (Q303, above), and holds a Y too low. ENCAJE's
 * rectangle ended ~1 unit lower than it started whatever the settle. */
/* 0.45 on the second console (2026-12-15, scope against the drawing's own start, settle 60): the
 * rectangle's joint step +0.99 / +0.49 / 0.00 / -0.30 units at 0 / 0.25 / 0.45 / 0.65 codes; at 0.45
 * the stadium's Y closure -0.79 -> 0.00 and tunnel rings' -> -0.1 and 0.0 (r10, r16). The step
 * did not follow the settle (0..240 cycles: +0.99..+1.63, the drift alone) nor the preload. */
#ifdef UVM2_PITREX
volatile float uvm2_curve_ycross = 0.45f;
#else
volatile float uvm2_curve_ycross;
#endif
#ifdef UVM2_PITREX
/* -4 was the camera's (the dome's end on the corner); the scope says -7.5: on IC303's X output,
 * curvecal's 60-unit move as a stroke and as a curve, 4 copies a frame, 2-3 captures each: at -4
 * the curve arrived 3.4% beyond the stroke (120.8 vs 116.8 codes), at -7.5 level with it (116.3
 * vs 116.8, noise +-1). Y, with no correction, came out +1.5% (117.5 vs 116), 2026-12-13. */
/* and -9 once OFF went to +12 (a later blank lets the last piece run longer): the curve's
 * arrival 76.0 against the stroke's 74.0-74.5 at -7.5, 74.0 at -9 (same rig, 2026-12-13). */
/* 2.6 (2026-12-15): curvecal's straight rightward curves, no crossing, against the same move as
 * strokes (60.2-60.5 for 60): 19.08/38.56/58.65/96.97 for 20/40/60/100 -- 0.4 units at the ends and
 * 2.6% of the length; at 2.6, 19.56 and 99.52. */
volatile float uvm2_curve_xgain = 2.6f;   /* -9 until 2026-12-14: it was taking back the zero
                                          * crossings' loss on a rightward move only (the scope: X
                                          * and Y come out at the same scale, ~88 DAC x cycles a unit) */
volatile int32_t uvm2_curve_lead = 12;
#else
volatile float uvm2_curve_xgain;     /* per cent added to a curve's X velocities */
volatile int32_t uvm2_curve_lead;    /* cycles the beam is lit before a curve's ramp */
#endif   /* the blank at a curve's end, cycles from its ramp's end */
/* WIN: cycles added to Y's share of X's correction (X integrates the next piece's Y for w
 * cycles, then its own). ENCAJE's rounded rectangle has always come out a TRAPEZOID on the
 * PiTrex: its horizontals parallel, its verticals leaning opposite ways -- X moving in step
 * with Y's velocity, which is what this term takes back if w falls short. Under test. */
#ifdef UVM2_PITREX   /* measured with a camera on ENCAJE's rectangle (hardware/camera, 2026-12-11) */
#  define UVM2_CURVE_WIN 0.f    /* 1.5 and ABS 14 until 2026-12-14: both took back the zero
                                  * crossings' loss through |y| or y (a vertical leg crosses on
                                  * every piece) -- right in one direction, wrong in the other */
#  define UVM2_CURVE_ABS 0.f
#else                /* the UVMC2 (2026-12-16, curvebasic: one straight line as a curve beside the
                      * same line as a stroke, four directions; the debug cartridge: the same, not
                      * measured). 0.3 and ABS 12 before, set by eye on ENCAJE: they only worked
                      * against each other. With GAP 1 the window is 8 cycles; RIGHT, LEFT and UP
                      * came parallel at -4.5 (a negative X lingers ~5 cycles into the next Y's
                      * window), DOWN with WNEG 9.8 on top (a negative Y lingers ~5 into X's) */
#  define UVM2_CURVE_WIN (-4.5f)
#  define UVM2_CURVE_ABS 0.f
#endif
volatile float uvm2_curve_win = UVM2_CURVE_WIN;
/* ABS: X's drift that goes with the SIZE of Y's value and not with its sign, per cent of |y|
 * over the window. Measured on the PiTrex with a camera (hardware/camera, 2026-12-11): the
 * rounded rectangle's left side, drawn down, and its right side, drawn up, BOTH drift to -X
 * (leans -0.066 and +0.038 in the photo: a trapezoid, 0.10 between them), and WIN only leaned
 * both the same way. An even error -- the DAC's, which errs by value -- does that. Under test. */
volatile float uvm2_curve_abs = UVM2_CURVE_ABS;
/* LEAK: the integrators leak towards the centre, so a piece far out arrives short of where it
 * was sent, in proportion to where it is. Each piece gets back leak/100 DAC units x cycles per
 * unit of its position. Found with a camera (2026-12-11): the KICK that closed a figure went
 * with the figure's place on the screen and nothing else -- the stadium at x ~ -60 closed at
 * ~44, the gorila at the centre at ~56, the rounded rectangle at x ~ +45 at ~66: 57 + 0.21 x --
 * and a diamond out at x 5..115 came out squeezed in X on its far side only. */
#ifdef UVM2_PITREX
#  define UVM2_CURVE_LEAK_X 0.f   /* 21 until 2026-12-14, fitted with a camera with the knobs above
                                   * (and stale memory); with uvm2_curve_cross the dome needed none */
#  define UVM2_CURVE_LEAK_Y 0.f
#else                /* the UVMC2 (2026-12-11; the debug cartridge: the same, not measured) */
#  define UVM2_CURVE_LEAK_X 5.f
#  define UVM2_CURVE_LEAK_Y (-40.f)
#endif
volatile float uvm2_curve_leak_x = UVM2_CURVE_LEAK_X;
volatile float uvm2_curve_leak_y = UVM2_CURVE_LEAK_Y;
/* Knobs to fit curves to the strokes they meet on a console (examples/encaje, CURVE_TUNE):
 * TAIL, cycles added to (or taken from) the last piece; ZERO X / Y, DAC units added to every
 * piece's velocity, for an integrator zero that is not the DAC's 0. All 0 = as designed. */
/* PiTrex: -1. A piece whose ramp runs out (a corner, or a steep end with uvm2_curve_end_stop)
 * runs ~1.5 counts past its T1, as the 6522's one-shot does; the pieces between are restarted
 * before that. On ENCAJE's wave (one such piece at its end) the joint to the stroke after it
 * opened at -3 and -2 and closed at -1 (camera, 2026-12-13). curvecal's 5-unit leg (two such
 * pieces) wanted -3 on the scope, ~0.5 units long at -1: not the general case. */
/* -3 since 2026-12-15: with uvm2_curve_cross and memory that starts clean, ENCAJE's calibration
 * dome ended on its corner at -3 (69.0 against 69.1 for the same dome as strokes) and past it at
 * -1. The -1 above was fitted with the old knobs and stale memory: the wave's joint to re-check. */
#ifdef UVM2_PITREX
volatile int32_t uvm2_curve_tail = -3;
#else
volatile int32_t uvm2_curve_tail;
#endif
volatile float uvm2_curve_zero_x, uvm2_curve_zero_y;
volatile uint32_t uvm2_curve_settle = 60u;   /* cycles after the SDK's jump, before lighting */
int uvm2_curve_clipped;

/* WHAT ONE WRITE REALLY TAKES, for the curve's own clock. A straight stroke's length is set by
 * T1 (hardware); a curve piece's is the time between its updates, i.e. the bus writes. On a
 * PiTrex that is measured (2 cycles, UVM2_CMD_MIN_CYCLES); on the UVMC2 the list assumes 1,
 * and the curves came out ~1.2-1.45x bigger than the strokes they should meet (examples/encaje,
 * 2026-12-11): not measured there yet. */
#ifndef UVM2_CURVE_WRITE_CYCLES
#define UVM2_CURVE_WRITE_CYCLES UVM2_CMD_MIN_CYCLES
#endif
/* EXTRA CYCLES AFTER EVERY WRITE OF A CURVE'S PIECE (0 on the PiTrex, 1 on the UVMC2). Measured on the UVMC2
 * (2026-12-16), where a write costs one cycle and not two as on the PiTrex: a straight line drawn
 * as a curve came out right going right, and diagonal going left (Y pulled down as far as X went)
 * or up (X pulled up as far as Y went) -- each axis taking the other's DAC value, by its sign, as
 * Q303's slow turn-off of a negative code would at one write a cycle. Counted in the pieces' time. */
#ifdef UVM2_PITREX
volatile uint32_t uvm2_curve_wgap;
#else
volatile uint32_t uvm2_curve_wgap = 1u;   /* the UVMC2: LEFT parallel at 1 (2026-12-16) */
#endif
/* uvm2_curve_wneg: cycles MORE that a NEGATIVE Y stays in X's window than a positive one (0 on
 * every board). On the UVMC2 with GAP 1 (2026-12-16, a straight line drawn as a curve against a
 * stroke beside it): UP (Y positive) came parallel with a window of ~3 cycles, DOWN (negative)
 * with ~11. XNEG could not stand for it: it also weighs X's OWN negative codes (the code
 * search below), so 277% there straightened DOWN and shortened LEFT, and bent UP. */
#ifdef UVM2_PITREX
volatile float uvm2_curve_wneg;
#else
volatile float uvm2_curve_wneg = 9.8f;    /* the UVMC2: DOWN parallel at 9.8 (83 fell short) */
#endif
static uint32_t curve_cost(uint32_t gap)
{
    gap += uvm2_curve_wgap;
    return gap + 1u < UVM2_CURVE_WRITE_CYCLES ? UVM2_CURVE_WRITE_CYCLES : gap + 1u;
}
static int curve_round(float v) { return (int)(v < 0.f ? v - 0.5f : v + 0.5f); }
static uint8_t curve_clip(float v)
{
    if (v > 127.f || v < -128.f) { uvm2_curve_clipped++; v = v > 0.f ? 127.f : -128.f; }
    return (uint8_t)curve_round(v);
}

/* Light or blank the beam AND say so in the SDK's books (s_beam_on for the SR dialect, s_pcr
 * for the PCR one), so the SDK's next write of either does not undo it. */
static void curve_beam(int lit, uint32_t gap)
{
    if (BEAM_VIA_SR) {
        uvm2_emit_raw(UVM2_VIA_SR, lit ? 0xFFu : 0x00u, gap);
        s_beam_on = lit;
    } else {
        s_pcr = (uint8_t)((lit ? (s_pcr | UVM2_PCR_BLANK_OFF) : (s_pcr & ~UVM2_PCR_BLANK_OFF)) | UVM2_PCR_ZERO_OFF);
        uvm2_emit_raw(UVM2_VIA_PCR, s_pcr, gap);
    }
}

/* Blank the beam where it is, the SDK's books kept: a test that holds the beam still (curvecal,
 * for a scope on the integrators) without burning a dot on the tube. */
void uvm2_draw_blank(void) { extend_stroke_t1ch(); curve_beam(0, 0); }

/* The beam blanked and held where it is for about `cycles` bus cycles: Port B written again with
 * the value the SDK already has for it (the ramp stays shut, the mux as it was), so nothing the
 * SDK caches changes. For a scope on the integrators: each hold is a plateau at the arrival. */
void uvm2_draw_dwell(uint32_t cycles)
{
    extend_stroke_t1ch();   /* the stroke before ends its ramp first, as beam_off lets it */
    curve_beam(0, 0);
    while (cycles) {
        const uint32_t g = cycles > 250u ? 250u : cycles;
        emit(UVM2_VIA_PORTB, s_portb, g);
        cycles -= g;
    }
}

/* The pieces, one at a time: segment i cut into `cut` equal parts. */
typedef struct {
    const float *x, *y; int n;
    int seg, part, cut, corner;
    float dx, dy;
    /* uvm2_curve_even: where the walk is (on the segment from point i to i+1, t units along
     * it), where the run ends (a corner or the last point), its pieces left and their length */
    int i, rend, left, rcorner;
    float t, step;
} curve_walk_t;
/* CORNERS. Where the polyline turns more than this at a point -- the cosine of the turn, so
 * 0.707 = 45 degrees -- the ramp is let run out exactly there and the next piece starts a new
 * one from the same point, the beam still lit: a corner, the way the SDK's own strokes make
 * one, with no re-zero and no jump. A line meeting a curve at an angle stays an angle. */
volatile float uvm2_curve_corner = 0.707f;
/* uvm2_runs_corner_cut: 1 lets Y runs (uvm2_curve_runs) cut a path at its corners as above; 0 (the
 * default) draws it as one ramp -- in runs every cut ends in a re-zero, see curve_draw_split */
volatile int uvm2_runs_corner_cut;
/* uvm2_curve_even 1: pieces of EQUAL length along each run between corners, cut out of the
 * polyline wherever they fall. 0: each segment cut on its own, as at first. A segment cut on its
 * own makes its pieces as long as its length allows: a .vec arch whose points are ~5 units
 * apart came out as pieces of 2.6, 2.6, 2.4, 2.4, 4.4, 4.2... -- every piece takes the same
 * time, so the beam's speed jumped from one to the next, and with it the weight of every
 * per-piece correction; the dome beside it, its points ~16 apart, had pieces all ~4 units and
 * came out right where the small arches did not (PiTrex, 2026-12-15). */
volatile int32_t uvm2_curve_even = 1;

static float curve_seglen(const curve_walk_t *w, int i)
{
    const float ex = w->x[i + 1] - w->x[i], ey = w->y[i + 1] - w->y[i];
    return __builtin_sqrtf(ex * ex + ey * ey);
}
/* does the polyline turn sharply at point k (between segments k-1 and k)? */
static int curve_turns_at(const curve_walk_t *w, int k)
{
    if (k <= 0 || k >= w->n - 1) return 0;
    const float ex = w->x[k] - w->x[k - 1], ey = w->y[k] - w->y[k - 1];
    const float fx = w->x[k + 1] - w->x[k], fy = w->y[k + 1] - w->y[k];
    const float el = __builtin_sqrtf(ex * ex + ey * ey), fl = __builtin_sqrtf(fx * fx + fy * fy);
    return el > 1e-3f && fl > 1e-3f && (ex * fx + ey * fy) / (el * fl) < uvm2_curve_corner;
}
static int curve_next_even(curve_walk_t *w, float *dx, float *dy, int *corner, float *mx, float *my)
{
    if (w->left == 0) {                         /* a new run, from point w->i (t = 0) */
        if (w->i >= w->n - 1) return 0;
        int k = w->i + 1;
        while (k < w->n - 1 && !curve_turns_at(w, k)) k++;
        float len = 0.f;
        for (int j = w->i; j < k; j++) len += curve_seglen(w, j);
        int cnt = (int)(len / UVM2_CURVE_STEP);
        if ((float)cnt * UVM2_CURVE_STEP < len) cnt++;
        if (cnt < 1) cnt = 1;
        w->rend = k, w->left = cnt, w->step = len / (float)cnt, w->rcorner = k < w->n - 1, w->t = 0.f;
    }
    /* from here ... */
    const float sl0 = curve_seglen(w, w->i);
    const float ox = w->x[w->i] + (sl0 > 1e-6f ? (w->x[w->i + 1] - w->x[w->i]) * w->t / sl0 : 0.f);
    const float oy = w->y[w->i] + (sl0 > 1e-6f ? (w->y[w->i + 1] - w->y[w->i]) * w->t / sl0 : 0.f);
    float nx, ny;
    if (w->left == 1) {                         /* ... to the run's end, exactly */
        w->i = w->rend, w->t = 0.f;
        nx = w->x[w->i], ny = w->y[w->i];
    } else {                                    /* ... one step along the polyline */
        float rem = w->step;
        for (;;) {
            const float sl = curve_seglen(w, w->i);
            if (w->t + rem < sl || w->i + 1 >= w->rend) { w->t += rem; break; }
            rem -= sl - w->t, w->i++, w->t = 0.f;
        }
        const float sl = curve_seglen(w, w->i);
        nx = w->x[w->i] + (sl > 1e-6f ? (w->x[w->i + 1] - w->x[w->i]) * w->t / sl : 0.f);
        ny = w->y[w->i] + (sl > 1e-6f ? (w->y[w->i + 1] - w->y[w->i]) * w->t / sl : 0.f);
    }
    *dx = nx - ox, *dy = ny - oy;
    *mx = (ox + nx) * 0.5f, *my = (oy + ny) * 0.5f;
    *corner = w->left == 1 && w->rcorner;
    w->left--;
    return 1;
}

static int curve_next(curve_walk_t *w, float *dx, float *dy, int *corner, float *mx, float *my)
{
    if (uvm2_curve_even) return curve_next_even(w, dx, dy, corner, mx, my);
    while (w->part >= w->cut) {
        if (++w->seg >= w->n) return 0;
        const float ex = w->x[w->seg] - w->x[w->seg - 1], ey = w->y[w->seg] - w->y[w->seg - 1];
        const float len = __builtin_sqrtf(ex * ex + ey * ey);
        int cut = (int)(len / UVM2_CURVE_STEP);
        if ((float)cut * UVM2_CURVE_STEP < len) cut++;
        if (cut < 1) cut = 1;
        w->cut = cut, w->part = 0, w->dx = ex / (float)cut, w->dy = ey / (float)cut;
        /* does the path turn sharply at this segment's end? */
        w->corner = 0;
        if (w->seg + 1 < w->n && len > 1e-3f) {
            const float fx = w->x[w->seg + 1] - w->x[w->seg], fy = w->y[w->seg + 1] - w->y[w->seg];
            const float fl = __builtin_sqrtf(fx * fx + fy * fy);
            if (fl > 1e-3f && (ex * fx + ey * fy) / (len * fl) < uvm2_curve_corner) w->corner = 1;
        }
    }
    w->part++;
    *dx = w->dx, *dy = w->dy;
    /* where the piece is: its middle, in the caller's units (the integrators leak by it) */
    *mx = w->x[w->seg - 1] + w->dx * ((float)w->part - 0.5f);
    *my = w->y[w->seg - 1] + w->dy * ((float)w->part - 0.5f);
    *corner = w->part == w->cut && w->corner;   /* the last part of a segment ending in a corner */
    return 1;
}

static int curve_draw_one(const float *x, const float *y, int n);

/* MEASUREMENT ONLY: cycles the beam is held still and dark on a curve's end point before its
 * re-zero, so a scope sees where the curve really ended (curvecal's circle). 0 = none. */
volatile int32_t uvm2_curve_end_dwell;

/* uvm2_curve_max_len > 0: a curve longer than this (units, along it) is drawn as consecutive
 * curves of at most about that length, each started by the SDK's exact jump to its first point.
 * A curve carries its error all along it: a 200-unit dome came out lopsided and its end off the
 * corner it should meet, while 60-unit arches beside it were right (PiTrex, 2026-12-12). With
 * uvm2_curve_lead the pieces' joints do not show. 0: one curve, however long. */
volatile float uvm2_curve_max_len;
extern volatile int uvm2_curve_bent;
void uvm2_draw_curves_long(void)
{
    uvm2_curve_bent = 1;
}
extern volatile int uvm2_bent_fast;
void uvm2_draw_curves_fast(void)
{
    uvm2_curve_bent = 1, uvm2_bent_fast = 1;
}
/* uvm2_curve_autodir: an OPEN curve with more of its travel going down the tube than up is
 * drawn from its last point to its first (0 on the PiTrex, 1 on the UVMC2). On the UVMC2 a negative Y code
 * stays on the DAC ~3x longer than a positive one (2026-12-16, curvebasic: a line drawn as a
 * curve came parallel to a stroke with X's window at ~3 cycles going up and ~13 going down, and
 * the downward one rippled): turned round, the same line is drawn with positive codes. A closed
 * curve (last point within half a unit of the first) is left as it is: either way round, half its
 * travel goes down. Down is the TUBE's, after uvm2_draw_rotate. */
#ifdef UVM2_PITREX
volatile int uvm2_curve_autodir;
#else
volatile int uvm2_curve_autodir = 1;      /* the UVMC2: a downward line rippled ~3 units, drawn up none */
#endif
#define CURVE_AUTODIR_MAX 256
#define RUNS_MAX_POINTS 256                  /* = RUNS_MAX, below */                 /* points turned round on the stack; longer: as given */

static int curve_draw_split(const float *x, const float *y, int n);
static int curve_draw_runs(const float *x, const float *y, int n);
extern volatile int uvm2_curve_runs;

/* uvm2_curve_bent: 1 draws every curve with uvm2_draw_bent's rules -- ONE stroke, Y loaded with
 * the ramp stopped where changing it would cross the DAC's sign, by height where the path is steep
 * (Y written once, the shape in X: Pole Position's way), straight stretches in long pieces. Why:
 * the run-drawn curve (0) rewrote Y with the ramp running at every turn of a corner, each write
 * kicked X (the window, the sign pulse), the model's corrections overshot and the figures came out
 * faceted and open; bent's closed and round on the same bezier data (ENCAJE, second console,
 * 2026-12-17). The PiTrex too since 2026-12-21: its split path (0) drew the calibration's stadium
 * sheared -- each half circle leaning, mirrored halves 20-40 photo pixels apart, rippling where
 * CURVE X straightened it -- on the Zero 2 that a tester's Atari logo came apart on; bent drew
 * the halves within 2-3 pixels of each other, live, same console and values. */
volatile int uvm2_curve_bent = 1;

/* The calibration's CURVES page draws through this: set by the first curve a game draws. Called
 * there by name, it would bring the whole curve code into every UVMC2 game, as v1.5.1 had just
 * stopped (13 AAE games overflowed SRAM, 2026-12-21). */
int (*uvm2_wizard_curve)(const float *x, const float *y, int n);

int uvm2_draw_curve(const float *x, const float *y, int n)
{
    uvm2_wizard_curve = uvm2_draw_curve;
    if (uvm2_curve_bent && n >= 2) return uvm2_draw_bent(x, y, n);
    if (uvm2_curve_autodir && n >= 2 && n <= CURVE_AUTODIR_MAX) {
        const float cx = x[n - 1] - x[0], cy = y[n - 1] - y[0];
        if (cx * cx + cy * cy > 0.25f) {
            float down = 0.f, up = 0.f;
            for (int i = 1; i < n; i++) {
                const float d = s_rotate ? -(x[i] - x[i - 1]) : y[i] - y[i - 1];
                if (d < 0.f) down -= d; else up += d;
            }
            if (down > up) {
                float rx[CURVE_AUTODIR_MAX], ry[CURVE_AUTODIR_MAX];
                for (int i = 0; i < n; i++) rx[i] = x[n - 1 - i], ry[i] = y[n - 1 - i];
                return curve_draw_split(rx, ry, n);
            }
        }
    }
    return curve_draw_split(x, y, n);
}

static int curve_draw_split(const float *x, const float *y, int n)
{
    if (uvm2_curve_runs && n >= 2 && n <= RUNS_MAX_POINTS) {
        /* Y runs: the whole path ONE ramp, corners and all (uvm2_runs_corner_cut 0). With 1, cut
         * at corners (a turn sharper than uvm2_curve_corner), each part its own ramp -- and each
         * part ends in a re-zero, so a figure of lines and curves came apart at its joints
         * (ENCAJE's wave, 2026-12-17: the curve met its lines only drawn as one ramp) */
        int a = 0, drawn = 0;
        for (int k = 1; k < n; k++) {
            int cut = k == n - 1;
            if (!cut && uvm2_runs_corner_cut) {
                const float ex = x[k] - x[k - 1], ey = y[k] - y[k - 1];
                const float fx = x[k + 1] - x[k], fy = y[k + 1] - y[k];
                const float el = __builtin_sqrtf(ex * ex + ey * ey), fl = __builtin_sqrtf(fx * fx + fy * fy);
                cut = el > 1e-3f && fl > 1e-3f && (ex * fx + ey * fy) / (el * fl) < uvm2_curve_corner;
            }
            if (cut) {
                const int r = curve_draw_runs(x + a, y + a, k - a + 1);
                if (r < 0) return r;
                drawn += r;
                a = k;
            }
        }
        return drawn;
    }
    const float maxl = uvm2_curve_max_len;
    if (maxl <= 0.f || n < 3) return curve_draw_one(x, y, n);
    int drawn = 0, a = 0;
    float run = 0.f;
    for (int i = 1; i < n; i++) {
        const float dx = x[i] - x[i - 1], dy = y[i] - y[i - 1];
        run += __builtin_sqrtf(dx * dx + dy * dy);
        if ((run >= maxl && i - a >= 2) || i == n - 1) {
            /* the piece's length split evenly: the last one not a stub */
            const int r = curve_draw_one(x + a, y + a, i - a + 1);
            if (r < 0) return r;
            drawn += r;
            a = i; run = 0.f;
        }
    }
    return drawn;
}

static int curve_draw_one(const float *x, const float *y, int n)
{
    if (n < 2) return 0;
    const float w = (float)(curve_cost(0) + curve_cost(CURVE_MUX) + curve_cost(CURVE_MUXOFF));   /* ORA=Y..ORA=X */
    const float s = (float)(curve_cost(CURVE_MUX) + curve_cost(CURVE_MUXOFF));                    /* sampled..ORA=X */
    const float P = w + (float)(curve_cost(0) + curve_cost(0) + curve_cost(CURVE_WAIT));
    /* units -> DAC velocity for one piece; the stage's gains are the tube's axes, so they
     * apply after the rotation, as on every other stroke */
    /* THE SCALE IS THE SDK'S, live: the strokes use DRAW_SCALE, which the console's calibration
     * sets (126 on the PiTrex of 2026-12-11, not the model's 160). With 160 fixed here every curve
     * came out 160/126 = 1.27x bigger than the strokes it should meet, on both boards. */
    const float scale = DRAW_SCALE ? (float)DRAW_SCALE : CURVE_SCALE;
    /* uvm2_curve_xgain: per cent added to every X velocity -- a curve that falls short along X by a
     * fraction of its length (a cloth's rows on the PiTrex, 2026-12-12: the error grew with the
     * curve's length) gets that fraction back. Under test. */
    float gx = scale / P * (1.f + uvm2_curve_xgain * 0.01f), gy = scale / P;
    if (s_stage_on) gx *= (float)s_stage_wq / 65536.f, gy *= (float)s_stage_hq / 65536.f;
    const float kick = uvm2_curve_kick;
    const float leak_x = uvm2_curve_leak_x * 0.01f, leak_y = uvm2_curve_leak_y * 0.01f;

    /* the pieces ahead, as DAC velocities on the tube's axes: [0] is the one being drawn */
    float rx[CURVE_LOOK + 1], ry[CURVE_LOOK + 1];
    int rc[CURVE_LOOK + 1];                   /* 1: the piece ends at a corner (its ramp runs out) */
    int have = 0;
    curve_walk_t walk = { x, y, n, 0, 0, 0, 0, 0.f, 0.f, 0, 0, 0, 0, 0.f, 0.f };
#define CURVE_PULL(k) do { float a_, b_, m_, n_; int c_;                                    \
        if (!curve_next(&walk, &a_, &b_, &c_, &m_, &n_)) break;                              \
        if (s_rotate) { float t_ = a_; a_ = b_; b_ = -t_; t_ = m_; m_ = n_; n_ = -t_; }      \
        { const float l_ = __builtin_sqrtf(a_ * a_ + b_ * b_);                              \
          const float sx_ = uvm2_curve_leak_dir && l_ > 0.f ? __builtin_fabsf(a_) / l_ : 1.f; \
          rx[k] = a_ * gx + leak_x * m_ / P * sx_; }                                       \
        ry[k] = b_ * gy + leak_y * n_ / P, rc[k] = c_;                                     \
        have++; } while (0)
    while (have <= CURVE_LOOK) { const int before = have; CURVE_PULL(have); if (have == before) break; }

    /* THE BEAM GOES THROUGH THE SDK'S OWN STATE. The first version lit and blanked with raw
     * PCR/SR writes the SDK never saw: its copy (s_pcr, s_beam_on) still said lit, so its next
     * re-zero wrote that copy back and the jump to the next curve crossed the screen LIT -- a
     * line from the centre to every curve's start (Bad Apple on the UVMC2, 2026-12-11). Doing
     * our own jump instead put every curve in the wrong place (it skips the SDK's mapping of
     * positions). So: the SDK's jump, with the beam blanked in the SDK's books before it. */
    /* A straight stroke just before ends in its T1CH write: let its ramp run out first, as the
     * SDK's own beam_off does. Blanking at once cut that stroke's end (a 5-unit leg after a
     * 60-unit stroke came out a dot) and the jump below set off with its ramp still running,
     * a second line under it (curvecal, PiTrex, 2026-12-12). */
    extend_stroke_t1ch();
    curve_beam(0, UVM2_CURVE_BLANK);
    uvm2_draw_penup();
    uvm2_draw_move_abs_q4(curve_round(x[0] * 16.f), curve_round(y[0] * 16.f));
    if (uvm2_curve_ddrb >= 1) uvm2_emit_raw(UVM2_VIA_DDRB, 0x9Fu, 0);
    if (uvm2_curve_preload && uvm2_curve_settle) {
        /* THE Y S&H LOADED WITH THE FIRST PIECE'S Y while the beam settles after its jump (the
         * ramp is off: nothing moves). Under test (2026-12-15): left holding the jump's own Y, a
         * closed curve ended lower than it started by more the more negative that jump's Y --
         * -0.2 units after a jump up, -2.2 after one 55 down (curvecal's circle against itself)
         * -- as if the hold kept some of the jump's value through the first pieces. */
        uvm2_emit_raw(UVM2_VIA_PORTA, curve_clip(ry[0]), 0);
        uvm2_emit_raw(UVM2_VIA_PORTB, 0x80u, uvm2_curve_settle);
        uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, 0);
    } else if (uvm2_curve_settle) uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, uvm2_curve_settle);

    int drawn = 0;
    float dith_x = 0.f, dith_y = 0.f;   /* the rounding carried to the next piece (uvm2_curve_dither) */
    int prev_xneg = 0;                  /* the X before on the DAC was negative (uvm2_curve_ycross) */
    int prev_run_end = 1;            /* the piece before ran its ramp out: its window was dark */
    while (have > 0) {
        /* Y for this piece and the next, solved backwards from the furthest piece in the ring.
         * If the curve's end is in sight its last piece has nobody after it and keeps its own
         * velocity; otherwise the furthest one is approximated (error (s/(P-s))^CURVE_LOOK). */
        /* a corner ends the run: the pieces after it start a ramp of their own, so they do not
         * reach back into this one */
        int last = have - 1, exact = last < CURVE_LOOK;
        for (int k = 0; k < last; k++) if (rc[k]) { last = k; exact = 1; break; }
        float yk = exact ? ry[last] : ry[last] * P / (P - s);
        float y1 = yk;
        for (int k = last - 1; k >= 0; k--) {
            if (k == 0) y1 = yk;                    /* piece 1's, before it becomes piece 0's */
            yk = (ry[k] * P - yk * s) / (P - s);
        }
        const float y0 = yk;
        /* X: the window carries the next piece's Y; and the kick. The last has no window.
         * EVERY PIECE WRITES Y, even when it comes out the value the S&H holds. A hybrid that
         * skipped those (only X changing mid-ramp, as the original GCE draw_curved_line does)
         * was tried on the UVMC2 (2026-12-11): half the trapezoid, but the stadium's closing
         * notched, and it was taken out -- one method, one set of constants per board. */
        /* a steep first or last piece: its window made dark, as at a corner (uvm2_curve_end_stop) */
        const int steep0 = __builtin_fabsf(ry[0]) > __builtin_fabsf(rx[0]);
        const int end_stop = uvm2_curve_end_stop && have > 1
            && ((drawn == 0 && steep0)
                || (have == 2 && __builtin_fabsf(ry[1]) > __builtin_fabsf(rx[1])));
        const int run_end = have == 1 || rc[0] || end_stop;   /* the ramp runs out after this piece */
        /* WIN adds to Y's share of X ONLY: putting it in the denominator too scaled every X
         * velocity -- the figures came out stretched sideways (ENCAJE, 2026-12-11) */
        const float f = uvm2_curve_wsplit;
        /* the kick along the piece's X (kick_dir), or always +X */
        float kx = kick;
        if (uvm2_curve_kick_dir) {
            const float m = __builtin_sqrtf(rx[0] * rx[0] + ry[0] * ry[0]);
            kx = m > 0.f ? kick * rx[0] / m : 0.f;
        }
        /* the window ahead (this piece's ramp still running while the next Y loads) and the one
         * behind (this piece's own Y, loaded while the piece before still ramped) */
        const float gn = 1.f + uvm2_curve_xneg * 0.01f;   /* a negative value's pull on X */
        /* + uvm2_curve_wneg cycles where that Y is negative: it stays on the DAC longer */
        const float ahead = !run_end
            ? y1 * (y1 < 0.f ? gn : 1.f) * (w + uvm2_curve_win + (y1 < 0.f ? uvm2_curve_wneg : 0.f)) : 0.f;
        const float behind = !prev_run_end
            ? y0 * (y0 < 0.f ? gn : 1.f) * (w + uvm2_curve_win + (y0 < 0.f ? uvm2_curve_wneg : 0.f)) : 0.f;
        float x0 = !run_end
            ? (rx[0] * P - f * ahead - (1.f - f) * behind + kx
               + uvm2_curve_abs * 0.01f * __builtin_fabsf(y1) * w) / (P - w)
            : (rx[0] * P - (1.f - f) * behind * P / (P + (float)uvm2_curve_tail + 1.5f)) / P;
        /* the crossings are the DAC CODE's sign bit: X's value as it will be written (a vertical
         * piece's X is the window's compensation alone, of the sign opposite to its Y) against the
         * Y before it and the Y after it (none after a piece whose ramp runs out). 0 counts with
         * the positives: a horizontal leftward piece, Y 0x00 then X 0xD2, crossed every time
         * (it overshot ~20 units in 80) while a rightward one, 0x00 then 0x2E, did not. */
        /* THE DAC CROSSING ZERO. Each time the code written to the DAC changes sign inside a
         * piece -- this piece's Y to its X, its X to the next Y -- X loses uvm2_curve_cross
         * units towards -X, whichever way the beam is going and nearly whatever the two codes
         * are. Measured on the PiTrex (scope on IC303): curvecal's bend lost ~0.9 units a
         * crossing (2026-12-14); a closed circle drawn with no correction lost 0.86 a crossing
         * at radius 50 AND at radius 80 (82 and 130 crossings, counted in the command list,
         * 2026-12-15). Corrections that followed the velocity instead (an X gain, ABS, a kick)
         * fitted one direction and broke the other: the loss does not turn round with the beam.
         * The crossings are counted on the X CODE WRITTEN, below, not on the X asked for: counted
         * before the correction, a small negative X that the correction turned positive crossed
         * no more and was corrected all the same -- the circles came out 7-9% over-corrected,
         * more the bigger they were, and one constant closed no two sizes (2026-12-15). NOT on a
         * piece whose ramp runs out (the curve's last ones, a corner's): corrected too, the
         * dome's end ran 2.6 units past its corner along X; left alone it arrived within 0.2
         * (scope against the same dome drawn with strokes, 2026-12-14). */
        const int cross_on = uvm2_curve_cross != 0.f && (!run_end || uvm2_curve_cross_end);
        prev_run_end = run_end;

        /* THE ROUNDING CARRIED (uvm2_curve_dither): a piece's velocity is a float and the DAC
         * takes whole codes. Rounded on its own, every piece of an even stretch lost the same
         * fraction the same way -- 20 pieces asking 10.4 got 10, eight code-pieces (~0.8 units)
         * short. Carried, what one piece's rounding leaves out goes into the next one's, in DAC x
         * cycles (pieces differ in how long their value is on), so where the curve has got to
         * never strays more than half a code-piece from where it should be. */
        float yw = y0 + uvm2_curve_zero_y, xw = x0 + uvm2_curve_zero_x;
        const float ty = P, txw = run_end ? P : P - w;
        if (uvm2_curve_dither) { yw += dith_y / ty; xw += dith_x / txw; }
        if (uvm2_curve_ycross != 0.f && prev_xneg && yw >= -0.5f) yw += uvm2_curve_ycross;
        const uint8_t yc = curve_clip(yw);
        uint8_t xc = curve_clip(xw);
        float xgot = (float)(int8_t)xc;   /* the X the piece really moves, in codes */
        const int pick = cross_on || gn != 1.f;
        if (pick) {
            /* the code whose own crossings leave it nearest the X asked for: a code c moves
             * c - k * lc, k its crossings (0, 1 or 2) with this Y and the next one. Searched
             * from the code asked for up to two corrections above it, and one either side. */
            /* a loss, in codes: X on the DAC P - w (P when the ramp runs out after it) */
            const float lc = cross_on ? uvm2_curve_cross * scale / (run_end ? P : P - w) : 0.f;
            /* after a piece whose ramp runs out nothing comes that counts: its own Y to X only */
            const int yn = (int8_t)yc < 0, y1n = y1 < -0.5f;
            const float lo_ = xw < 0.f ? xw : xw / gn, hi_ = xw + 2.f * lc;
            const int lo = (int)curve_round(lo_ < xw / gn ? lo_ : xw / gn) - 1;
            const int hi = (int)curve_round(hi_ > hi_ / gn ? hi_ : hi_ / gn) + 1;
            float best = 1e9f;
            for (int c = lo; c <= hi; c++) {
                if (c < -128 || c > 127) continue;
                const int k = uvm2_curve_cross_dir
                    ? 2 * ((yn && c >= 0) + (run_end ? 0 : (c < 0 && !y1n)))
                    : ((c < 0) != yn) + (run_end ? 0 : ((c < 0) != y1n));
                const float got = (float)c * (c < 0 ? gn : 1.f) - (float)k * lc, e = __builtin_fabsf(got - xw);
                if (e < best) { best = e; xc = (uint8_t)(int8_t)c; xgot = got; }
            }
        }
        if (uvm2_curve_dither) {
            /* only the rounding: a value the DAC cannot reach (clipped) is not carried on */
            const float ry = yw - (float)(int8_t)yc;
            const float rx = pick ? xw - xgot : xw - (float)(int8_t)xc;
            dith_y = (ry > 0.5f ? 0.5f : ry < -0.5f ? -0.5f : ry) * ty;
            /* X's carry is wider where the crossings are corrected: near zero no code moves
             * what was asked -- with Y positive, 0 moves 0 and -1 crosses twice and moves
             * -1 - 2 * lc (~-4 codes): a dead band. Clamped to half a code, what a piece in it
             * could not do was lost, and how many pieces fell in it changed with their number:
             * a tunnel ring 37 pieces long closed 2 units off where 38 closed (2026-12-15).
             * Carried whole, a run that asks -2 alternates 0 and -4, as rounding alternates. */
            const float xl = cross_on ? 0.5f + 2.f * uvm2_curve_cross * scale / (P - w) : 0.5f;
            dith_x = (rx > xl ? xl : rx < -xl ? -xl : rx) * txw;
        }
        uvm2_emit_raw(UVM2_VIA_PORTA, yc, (0) + uvm2_curve_wgap);
        /* Port B with bit 7 SET, as every write of the SDK's own: with T1 driving PB7 it does
         * nothing, but the SDK leans on it whenever T1 lets go of PB7 -- a 0 there is the ramp
         * running. The first version wrote 0x00/0x01: the ramp ran from the centre after the
         * curve, a line out of (0,0) on the console (curvetest and Bad Apple, 2026-12-11). */
        uvm2_emit_raw(UVM2_VIA_PORTB, 0x80u, (CURVE_MUX) + uvm2_curve_wgap);           /* mux on: the S&H follows */
        uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, (CURVE_MUXOFF) + uvm2_curve_wgap);        /* mux off: Y held */
        uvm2_emit_raw(UVM2_VIA_PORTA, xc, (0) + uvm2_curve_wgap);   /* X takes the DAC directly */
        prev_xneg = (int8_t)xc < 0;
        /* every piece's ramp is restarted before it runs out, except the last one's: that one
         * gets T1 = one piece, so it is no longer than the others */
        int32_t last_t1 = (int32_t)P + uvm2_curve_tail;
        if (last_t1 < 2) last_t1 = 2;
        if (last_t1 > 255) last_t1 = 255;
        const uint32_t t1 = run_end ? (uint32_t)last_t1 : 255u;
        /* after a corner's piece, wait for its ramp to run out (and 3) before the next one */
        const uint32_t after = ((rc[0] || end_stop) && have > 1) ? (uint32_t)last_t1 + 3u : CURVE_WAIT;
        if (drawn == 0 && uvm2_curve_lead > 0) {
            /* LIT AHEAD OF THE RAMP (uvm2_curve_lead): the beam is turned on through the shift
             * register, which takes ~8 cycles to shift the light out, and lit after T1CH the
             * curve ran its first units dark -- a gap at every curve's start, seen in pieces
             * as dashes (a rope on the PiTrex, 2026-12-12). Turned on this many cycles before
             * T1CH instead. */
            const uint32_t c0 = curve_cost(0);
            const uint32_t lead = (uint32_t)uvm2_curve_lead;
            curve_beam(1, lead > 2 * c0 ? lead - c0 - 1u : 0u);
            uvm2_emit_raw(UVM2_VIA_T1CL, t1 & 0xFFu, (0) + uvm2_curve_wgap);
            uvm2_emit_raw(UVM2_VIA_T1CH, t1 >> 8, (after) + uvm2_curve_wgap);
        } else if (drawn == 0) {
            uvm2_emit_raw(UVM2_VIA_T1CL, t1 & 0xFFu, (0) + uvm2_curve_wgap);
            uvm2_emit_raw(UVM2_VIA_T1CH, t1 >> 8, (1) + uvm2_curve_wgap);
            curve_beam(1, after - 3u);
        } else if (uvm2_curve_ddrb >= 2 && curve_cost(after) >= curve_cost(0) + 1u) {
            uvm2_emit_raw(UVM2_VIA_T1CL, t1 & 0xFFu, (0) + uvm2_curve_wgap);
            uvm2_emit_raw(UVM2_VIA_T1CH, t1 >> 8, (0) + uvm2_curve_wgap);
            uvm2_emit_raw(UVM2_VIA_DDRB, 0x9Fu, (curve_cost(after) - curve_cost(0) - 1u));
        } else {
            uvm2_emit_raw(UVM2_VIA_T1CL, t1 & 0xFFu, (0) + uvm2_curve_wgap);
            uvm2_emit_raw(UVM2_VIA_T1CH, t1 >> 8, (after) + uvm2_curve_wgap);
        }
        drawn++;
        /* THE CORNER FLAG MOVES WITH ITS PIECE. The first version shifted rx/ry and left rc
         * where it was: after the first shift every corner was flagged on the wrong piece, the
         * ramp ran out where nothing turned and kept going through the turns -- a square and a
         * diamond on the PiTrex that no constant closed (2026-12-11). */
        for (int k = 0; k < have - 1; k++) rx[k] = rx[k + 1], ry[k] = ry[k + 1], rc[k] = rc[k + 1];
        have--;
        CURVE_PULL(have);
    }
#undef CURVE_PULL
    {   /* let the last piece finish (its T1 is P + TAIL), and blank AS IT ENDS: this wait
         * counts from the PORTB write, which comes CURVE_WAIT + 1 after the last T1CH. The first
         * version waited the whole P + TAIL from here, so the beam sat lit on the curve's end
         * point ~7 cycles with the ramp stopped: a spur where every closed figure closes, seen
         * with the brightness down (ENCAJE on the PiTrex, 2026-12-11). uvm2_curve_off moves the
         * blank, in cycles: + later, - earlier. */
        int32_t end = (int32_t)P + uvm2_curve_tail - (int32_t)(CURVE_WAIT + 1u) + uvm2_curve_off;
        uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, (uint32_t)(end < 2 ? 2 : end > 255 ? 255 : end));
    }
    s_portb = 0x81u;                 /* what port B really holds now (mux off, channel 0) */
    curve_beam(0, UVM2_CURVE_BLANK);
    for (uint32_t c = uvm2_curve_end_dwell > 0 ? (uint32_t)uvm2_curve_end_dwell : 0u; c; ) {
        const uint32_t g = c > 250u ? 250u : c;   /* held dark on the end point (a scope's plateau) */
        emit(UVM2_VIA_PORTB, s_portb, g);
        c -= g;
    }
    vx_t1cl_forget();
    uvm2_draw_invalidate();          /* the DAC and the S&H are not what the SDK last left */
    uvm2_draw_reset();               /* the curve ended where the SDK does not know: re-zero */
    curve_beam(0, 0);                /* and blanked in the books after it, whatever the re-zero did */
    s_rezero_owed = 1;               /* and the next reset does it again, in full (see the flag) */
    return drawn;
}

/* POLE POSITION'S CURVE (uvm2_draw_xonly): ONE ramp, Y's velocity sampled ONCE, and only X's
 * rewritten from then on. Read from Pole Position's own VIA writes (GCE 1983; its road edges,
 * $03FD-$043E: ORA=Y, ORB=0 -- mux on and ramp on --, ORB=1, then ORA = an X from a table every
 * 67 cycles, 23 times; hardware/curve6809/pole, 2026-12-16). Y is never on the DAC again while X
 * integrates: no window, no sample-and-hold, nothing of uvm2_draw_curve's Y-sign problem. The
 * price: Y moves at ONE speed, so the points must come EVENLY SPACED IN Y (y[k] = y[0] + k * dy);
 * each piece takes the X change to the next point. For a road edge, a hanging rope, a waveform
 * swept down the screen. Not rotated by uvm2_draw_rotate. Under test.
 * uvm2_xonly_wait: cycles after each piece's T1CH (its X holds that long; 6 as a curve's pieces). */
volatile uint32_t uvm2_xonly_wait = 6u;
/* uvm2_xonly_len: per cent added to both velocities (the PiTrex, 2026-12-16: the shapes came out
 * shorter than their strokes). uvm2_xonly_cross: units X loses each time its code changes sign
 * between pieces (uvm2_curve_cross's loss, by Q303), given back on the piece after. Under test. */
#ifdef UVM2_PITREX
volatile float uvm2_xonly_len = 17.f;   /* the second console (192.168.1.35), polecurve's four shapes
                                         * against two fixed strokes and their own stroke copies,
                                         * by eye, 2026-12-16; C 0 was right on all of them */
#else
volatile float uvm2_xonly_len = 17.f;   /* the UVMC2: the same 17 to reach the fixed stroke at the
                                         * bottom (its vertical stroke copy overshoots that one),
                                         * once the piece was counted without GAP (2026-12-16) */
#endif
#ifdef UVM2_PITREX
volatile float uvm2_xonly_cross = 0.79f;  /* uvm2_curve_cross's own measurement on this console; NOT
                                           * yet checked on xonly (its first try had the bugs) */
#else
volatile float uvm2_xonly_cross = 1.3f;   /* the UVMC2, scope on X (200 mV/div) along ROAD held at
                                           * full bend, 2026-12-17: a 1.3-unit step at the X velocity's
                                           * sign change with C 0; C 1.1 took 1.1 of it, 1.3 all */
#endif
int uvm2_draw_xonly(const float *x, const float *y, int n)
{
    if (n < 2) return 0;
    const uint32_t wait = uvm2_xonly_wait;
    /* the piece's REAL cycles: its writes are emitted without uvm2_curve_wgap, which curve_cost
     * adds -- counted with it, the UVMC2 (GAP 1) took a piece of 10 cycles for 14 and drew every
     * shape short: L 60-68 to reach its strokes (polecurve, 2026-12-16) */
    const uint32_t c0 = 1u < UVM2_CURVE_WRITE_CYCLES ? UVM2_CURVE_WRITE_CYCLES : 1u;
    const uint32_t cw = wait + 1u < UVM2_CURVE_WRITE_CYCLES ? UVM2_CURVE_WRITE_CYCLES : wait + 1u;
    const float P = (float)(c0 + c0 + c0 + cw);
    const float scale = DRAW_SCALE ? (float)DRAW_SCALE : CURVE_SCALE;
    const float len = 1.f + uvm2_xonly_len * 0.01f;
    float gx = scale / P * len, gy = scale / P * len;
    if (s_stage_on) gx *= (float)s_stage_wq / 65536.f, gy *= (float)s_stage_hq / 65536.f;
    const float dy = (y[n - 1] - y[0]) / (float)(n - 1);
    const uint8_t yc = curve_clip(dy * gy);
    const float lc = uvm2_xonly_cross * scale / P;   /* the crossing's loss, in codes for a piece */
    int prev_neg = 0;                                /* the last X code's sign bit */

    extend_stroke_t1ch();
    curve_beam(0, UVM2_CURVE_BLANK);
    uvm2_draw_penup();
    uvm2_draw_move_abs_q4(curve_round(x[0] * 16.f), curve_round(y[0] * 16.f));
    /* Y into the sample-and-hold while the beam settles, then never again */
    uvm2_emit_raw(UVM2_VIA_PORTA, yc, 0);
    uvm2_emit_raw(UVM2_VIA_PORTB, 0x80u, uvm2_curve_settle ? uvm2_curve_settle : 2u);
    uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, 0);
    float carry = 0.f;                       /* X's rounding, carried to the next piece */
    int32_t last_t1 = (int32_t)P + uvm2_curve_tail;
    if (last_t1 < 2) last_t1 = 2;
    if (last_t1 > 255) last_t1 = 255;
    for (int k = 0; k < n - 1; k++) {
        float want = (x[k + 1] - x[k]) * gx + carry;
        /* THE SIGN BIT, ONCE. Where X's velocity goes through zero the rounding alternated -1 and
         * 0 for several pieces, and every -1 -> 0 is a crossing that loses (Q303 keeps the sign
         * bit ~0.65 us): a ROAD whose bottom swung right rippled exactly where its X velocity
         * changed sign (polecurve, PiTrex, 2026-12-16; C did not cure it). So the code keeps the
         * last one's sign until what is asked is a whole code past zero, the rest carried; 0
         * counts with the positives, as the DAC's sign bit does. */
        int c = (int)curve_round(want);
        if (prev_neg && c >= 0 && want < 1.f) c = -1;
        else if (!prev_neg && c < 0 && want > -1.f) c = 0;
        /* a negative code followed by a positive one loses lc towards -X: asked for more */
        if (prev_neg && c >= 0) c = (int)curve_round(want + lc);
        const uint8_t xc = curve_clip((float)c);
        carry = want - (float)(int8_t)xc + (prev_neg && c >= 0 ? lc : 0.f);
        if (carry > 2.f) carry = 2.f; else if (carry < -2.f) carry = -2.f;
        prev_neg = (int8_t)xc < 0;
        uvm2_emit_raw(UVM2_VIA_PORTA, xc, 0);
        const uint32_t t1 = k == n - 2 ? (uint32_t)last_t1 : 255u;
        uvm2_emit_raw(UVM2_VIA_T1CL, t1 & 0xFFu, 0);
        if (k == 0) {
            uvm2_emit_raw(UVM2_VIA_T1CH, t1 >> 8, 1);
            curve_beam(1, wait > 3u ? wait - 3u : 0u);
        } else {
            uvm2_emit_raw(UVM2_VIA_T1CH, t1 >> 8, wait);
        }
    }
    {   /* as uvm2_draw_curve: blank as the last piece's ramp runs out */
        int32_t end = last_t1 - (int32_t)(wait + 1u) + uvm2_curve_off;
        uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, (uint32_t)(end < 2 ? 2 : end > 255 ? 255 : end));
    }
    s_portb = 0x81u;
    curve_beam(0, UVM2_CURVE_BLANK);
    vx_t1cl_forget();
    uvm2_draw_invalidate();
    uvm2_draw_reset();
    curve_beam(0, 0);
    s_rezero_owed = 1;
    return n - 1;
}

/* BENT STROKES (uvm2_draw_bent): a smooth path drawn by the rules that make STROKES work on every
 * console, and nothing else.
 *
 * Why (2026-12-17): the same ABISAL image closed its curves on one console and not on another.
 * On the second, when the DAC goes from a negative code to one >= 0, it gives (new - 128) for
 * ~2.2 us -- Q303 holding the sign bit -- measured on VOUT against E: 2.35 us for a new value of
 * 1, 2.16 for 30, ~1.7 for 100 (hardware/uvm2/tramos/scope/sp_*). Every curve method so far
 * changed the DAC WHILE THE RAMP RAN and loaded the Y hold in 1-3 cycles: the length of that
 * pulse went straight into the picture, and its length is the console's. Strokes never see it:
 * the SDK writes their Y and X with the ramp stopped and waits longer than the pulse.
 *
 * So, two rules:
 *  1. Y is written ONLY with the ramp stopped, held connected longer than the pulse. A path is
 *     cut into SEGMENTS of one Y velocity each; between two, the ramp stops (beam blanked) and
 *     starts again from where the beam is -- no re-zero, as consecutive strokes.
 *  2. Inside a segment only X changes, and never from a negative code to one >= 0 (that step is
 *     the pulse). A segment ends where X's velocity would have to make it; the next segment
 *     loads its X with the ramp stopped and waits the pulse out before starting.
 * A STEEP segment (|dx/dy| <= BENT_STEEP) is drawn by HEIGHT: Y at one speed, each piece's X
 * aimed at where the path is at the height the beam will have -- exact for any shape that keeps
 * Y's direction (Pole Position's way). A FLAT one by LENGTH: Y at the chord's speed, cut until
 * the path stays within BENT_TOL of that chord.
 *
 * The constants are measurements or the beam's own resolution, none to be tuned per console. */
#define BENT_SIGN_PULSE_CYCLES 4u   /* 2.35 us, the longest measured, in E cycles (0.667 us), up */
/* Y's window, as a stroke's (vectrex-draw emit.rs: ORB=0 with gap 10*E, a window of 11): the hold's
 * time constant is ~1.8 us = 2.7 cycles, so 11 cycles leave ~2% of the old Y. The first try held 6
 * (~11% left): after a move with Y 122 the stadium's first segment drifted ~4 units (2026-12-17). */
#define BENT_HOLD_CYCLES 11u
/* RAMP stays shut ~1.2 us past T1's count (tramos' scope fit, tools/uvm2_runs_replay.c TAIL_US,
 * at its 0.4165 us a cycle): ~2.9 cycles more of the last piece's velocities when a segment
 * stops. Left out, a segment ending fast overshot ~2 units in the simulator (ENCAJE's left
 * figure, X 110 on the last piece). Counted in the model; the wait after it is unchanged. */
/* per cent MORE than the model's that a code moves the beam in a bent curve, each axis */
volatile float uvm2_bent_gain_x, uvm2_bent_gain_y;
/* per cent MORE that a negative value on the DAC moves X than a positive one (uvm2_curve_xneg's
 * measurement, which bent did not have) */
volatile float uvm2_bent_xneg = 0.3f;
static float bent_x(float code) { return code < 0.f ? code * (1.f + uvm2_bent_xneg * 0.01f) : code; }
volatile float uvm2_bent_tail = 2.9f;
/* uvm2_bent_joins: which segments may join with the ramp running: 2 all that need no sign step, 1
 * only those on the positive side, 0 none. The PiTrex: 1, by camera (the Zero 1's console,
 * 2026-12-19): a zigzag drawn leftwards, up then down with X negative, fell ~4 units a tooth with
 * the negative join running and came back level with it stopped; drawn rightwards it was level
 * either way. Why is open. The UVMC2 had kept 2, as its figures closed: the same zigzag falls
 * there, by 60 units in three teeth (serpentina's parts(), sn_side -4, the same day): 1 too.
 * The Zero 2: 0, by camera (2026-12-20, originals/phosphor). A side going up that joins a top going
 * right left the beam ~2.5 units high at every such corner, whatever the figure's size: a small
 * outline stayed open by that much and a wide flat top came out sloping. No value of uvm2_bent_left
 * takes it out (20 to 30 close that corner and throw the other figures off); stopped, all close.
 * The Zero 1 the same, with the same film and the same cure (2026-12-20). And the UVMC2, the same
 * day, frames of the film frozen: with 1, a square of ~10 units came out as a D (its two joins on
 * the positive side rounded off), a screen's outline with one corner cut and a step in its top;
 * with 0 all of them square and closed, and the same frames a second in 17 scenes. 0 everywhere. */
volatile int uvm2_bent_joins = 0;
#define BENT_RAMP_TAIL uvm2_bent_tail
/* A RUNNING join's window, short: there is no sign step to wait out (the join was chosen for
 * that), only the hold to charge, and it charges fast -- lengthening the strokes' Y window from 2
 * to 14 cycles changed nothing on the console (vectrex-draw emit.rs, 2026-08-18), and the
 * simulator's hold, fitted on the scope, charges with 0.3 us (~0.7 cycles). runs wrote Y in
 * 2 + 1 cycles and matched. The long window (11) made X integrate the new Y ~13 cycles at every
 * running join: the beam slowed at the corner and left a dot, as a stop did (2026-12-17). */
#define BENT_RUN_WINDOW 2u
#define BENT_HOLD_TAU 0.7f          /* the hold's time constant, cycles (0.3 us, the simulator's fit) */
/* uvm2_bent_left: what is LEFT of the old Y in the hold after that window, per cent of the step. Not a
 * lag: the channel closes with it inside and the whole segment runs at that Y. By camera (serpentina's
 * parts(), the PiTrex, 2026-12-19): 140 units up after 140 down, joined running, came ~9 short; the same
 * up by itself, or after a stop, right on its mark. So Y is written past its value by what will be
 * left, and the model takes what the hold really gets. 0: as before. The UVMC2 asks for the same. */
volatile float uvm2_bent_left = 3.2f;
/* uvm2_bent_tol: units a flat segment may leave its chord by. It was 0.5, half the smallest step a
 * coordinate has: the top of a dome 15 to 20 units across its half came out as straight lines of ~8
 * units, a corner at each join (ABISAL's jellyfish). By camera on the UVMC2 (serpentina's semis(),
 * five sizes, eight tilts, 2026-12-19): 0.12 round; 0.06 no better; slowing the beam instead leaves
 * the corners. It costs Bad Apple 7% more beam over the film: 16 of 6414 frames past 20 ms on the
 * PiTrex (4 before), 1 on the UVMC2 (none). */
volatile float uvm2_bent_tol = 0.12f;
#define BENT_TOL uvm2_bent_tol
#define BENT_XMAX  110.f            /* codes: X's velocity with room for the offset and the carry */
#define BENT_STEEP 4.f              /* |dx/dy| a by-height segment starts at: ~14 degrees off horizontal */
/* uvm2_bent_steep_max: |dx/dy| a by-height segment carries on to (16: Y's code still ~7 with X at
 * BENT_XMAX). The whole segment runs at the Y its flattest point allows, so a high value makes
 * slow segments: a bezier petal's steep side ran on to its tip and took twice the beam time of
 * the same petal as 25 points, and an arc glowed three times brighter than a line (2026-12-17).
 * At 4 (= BENT_STEEP, no hysteresis) the simulator drew the petal up to 2.6x faster and the
 * rectangle and the stadium 25% faster, closing 3.2 and 3.3 units off where 16 left 5.7 and 5.3. */
volatile float uvm2_bent_steep_max = 4.f;   /* 4 since 2026-12-17: faster and closer in the simulator, no new stops */
/* uvm2_bent_speed: the beam's speed on bent's curves, times UVM2_CURVE_STEP a piece (1). Faster is
 * dimmer and shorter: a scene whose lines take more than a frame (ENCAJE's flower, ~28000 bus
 * cycles, every frame over) sets it higher while it draws that much. */
volatile float uvm2_bent_speed = 1.f;
#define BENT_STEEP_MAX (uvm2_bent_steep_max > BENT_STEEP ? uvm2_bent_steep_max : BENT_STEEP)
#ifndef BENT_MAX                    /* the debug cartridge's BIOS builds it smaller (its build.rs) */
#define BENT_MAX   1024             /* points: a baked bezier at ~1.5 units a point (ENCAJE's knot, ~1600 units, cut short at 256) */
#endif
#define BENT_SEG_MAX 256            /* segments: ENCAJE's knot needs ~70 and the rest was dropped at 64 */
#define BENT_TURN 0.3f              /* units: a turn smaller than this does not show */
/* BENT_LOCK: units a segment may be carried off its path by RULE 2. Once X has gone negative it
 * stays at -1 or lower, so the beam cannot go straight up or down any more: it leans left by at
 * least (1 - off_x) codes for Y's. A side after a rounded corner leaned up to 2 units over 85, or 1,
 * as the roundings fell in that frame: it trembled (originals/phosphor's console, the camera
 * closing in, 2026-12-20). Where the path would be left behind by more than this, the segment is
 * cut at the last point it could follow, and the next one starts with X free. */
#define BENT_LOCK 0.3f
#define BENT_Z_HOLD 9u               /* cycles Z's hold is connected, as set_z's brightness batch */
/* uvm2_bent_end_dim: per cent of the brightness the beam keeps while a segment's ramp has stopped
 * and the deflection is still arriving (BENT_END_LIT). 100: unchanged, the dot it leaves at every
 * stopped join (the console, 2026-12-17: "se ven los puntos"); lower dims it, the Z written with
 * the ramp stopped (the DAC moves nothing then) and put back before the next segment's Y. */
volatile int uvm2_bent_end_dim = 100;
/* uvm2_bent_speed_z: 1 gives each run of segments between two stops a brightness for its speed
 * (see THE BRIGHTNESS BY SPEED in uvm2_draw_bent); 0 one Z for the whole path */
volatile int uvm2_bent_speed_z;   /* 0: on the console a linear Z put the slow runs below the cutoff (2026-12-17) */
#define BENT_LONG_PIECE 200u        /* cycles: the longest piece a straight segment is cut into (T1 counts 255) */
#define BENT_PIECE_WAIT 6u          /* cycles after each piece's T1CH (as uvm2_draw_xonly's) */
/* A segment ends as a stroke does (vectrex-draw emit.rs, draw_line: wait_ramp(..., e(4) +
 * blank_settle)): the beam stays lit 4 + uvm2_blank_settle_e cycles after T1 runs out -- the beam
 * still arriving. The first console try blanked 2 cycles after the ramp: every join between two
 * segments a gap (ENCAJE on the UVMC2, 2026-12-17). The stroke's own measured value, no new one. */
#define BENT_END_LIT (4u + (uint32_t)(uvm2_blank_settle_e > 0 ? uvm2_blank_settle_e : 0))
/* Swept on the console (ENCAJE, UVMC2, 2026-12-17), 2/4/8/12/16 cycles: the joins after a slow
 * segment close at any of them; the stadium's corners, after a fast one (X ~70 codes), stay open
 * up to 12 and close at 16 -- what the deflection still owes is its lag times the speed. 16 is
 * the stroke's own end (4 + blank_settle 12), and so is the dot it leaves at a corner. */
/* uvm2_bent_lit_speed: the end speed, codes, that needs all of BENT_END_LIT; a slower end stays lit
 * in proportion, never under 2 cycles (the sweep above: after a slow segment any of them closes).
 * Lit the whole time whatever the speed, the beam stood still at some 67 joins a frame of Bad Apple,
 * each a bright dot (2026-12-19). 0: all of it, always. 50 by camera, the tube dim, the PiTrex: at 70
 * the slow joins of a dress's hem begin to open, at 100 many do; at 30 the dots are back. */
volatile int uvm2_bent_lit_speed = 50;
/* The beam is lit by the VIA's shift register (BEAM_VIA_SR), a bit every 2 cycles: a write that
 * comes while the one before is still going out is LOST. 0x00 written 5 cycles after a speck's 0xFF
 * left the beam lit all the way back to the zero: a faint line to the centre of the screen, from
 * the small outlines only (2026-12-19). So no two writes are closer than this... */
#define BENT_SR_BUSY 19u
/* ...and a stroke shorter than the register is written as its own pattern (the top bit first): as
 * many lit bits as it lasts, then dark by itself. */
static uint32_t bent_sr_pattern(uint32_t cycles)
{
    const uint32_t bits = (cycles + 1u) / 2u;
    return bits >= 8u ? 0xFFu : (0xFF00u >> (bits ? bits : 1u)) & 0xFFu;
}
static uint32_t bent_end_lit(float vx, float vy)
{
    const float v = __builtin_sqrtf(vx * vx + vy * vy), all = (float)uvm2_bent_lit_speed;
    if (all <= 0.f || v >= all) return BENT_END_LIT;
    const uint32_t lit = (uint32_t)((float)BENT_END_LIT * v / all + 0.5f);
    return lit < 2u ? 2u : lit;
}

/* what DAC code 0 moves (codes). The console's analog, not the cartridge's: the SAME numbers close
 * on the PiTrex and on the UVMC2, now that a curve loads its own zero reference (uvm2_bent_zero).
 * By camera with the whole screen in view, 2026-12-19, hardware/pitrex/serpentina, with
 * uvm2_bent_xneg 0.3, uvm2_bent_left 3.2 and off_y -12: 15 lines in one stroke, 2647 units, up and
 * down or across, and a circle of three laps each way round. (Before: 0.84 and 110 on the UVMC2,
 * -0.33 and -40 on the PiTrex, each making up for its card's zero.) */
volatile float uvm2_bent_off_x = -0.11f;
#define BENT_OFF_X uvm2_bent_off_x
/* uvm2_bent_off_y: what Y's DAC code 0 moves with Y loaded as a stroke's (ramp stopped), in
 * HUNDREDTHS of a code -- an int, so wifimem.py and ENCAJE's "BENT OY" knob can set it -- tuned
 * by hand on the scope (2026-12-17). runs' 210 was measured with Y rewritten while the ramp ran,
 * another condition. Measured so far:
 *   UVMC2, second console: 105 from two photos (210 ends ~4 units low, 0 ~4 high), within
 *   +-1.4 codes on the scope; by eye 95 closed best. Then, with the bezier figures, no smoothing
 *   and flat lines in long pieces (2026-12-17), 110 by eye: the rectangle's bottom seam closes.
 *   PiTrex, same console, scope on IC303 pins 1 (Y) and 14 (X), ENCAJE's stadium alone: 0 ends
 *   +1.9 codes low, -60 ends 1.7-2.0 codes high; -30 and -15 both within +-1 code on the scope
 *   (its noise), and by eye -30 overlaps, -15 closes: -15. Not the console's alone:
 *   what made the two cartridges differ was the zero reference, each card's caught half charged.
 *   All of these were measured on top of that: with uvm2_bent_zero, -12 on both (2026-12-19).
 *   The Zero 2, its joins stopped: 3 (2026-12-20, by camera: an outline of ~560 units ends high at -12,
 *   closes between 0 and 10; a small one closes at all of them).
 *   The Zero 1, its joins stopped: 0 (2026-12-20, by camera, the same outline: high at -12 and -4,
 *   closes at 0, a trace low at 3, low at 9).
 *   The UVMC2, its joins stopped: 0 (2026-12-20, by camera, an outline of ~360 units: high at -12,
 *   closes at -4 and 0, a trace low at 4, low at 10). */
#if defined(UVM2_PITREX) && defined(__ARM_ARCH) && __ARM_ARCH >= 7
volatile int uvm2_bent_off_y = 3;
#else
volatile int uvm2_bent_off_y = 0;
#endif
#define BENT_OFF_Y ((float)uvm2_bent_off_y * 0.01f)

/* uvm2_bent_zero: a curve loads the ZERO REFERENCE (C305, both axes') itself before it starts: DAC 0, the
 * channel open until it has settled, as the BIOS does. What uvm2_draw_reset leaves there is the card's
 * calibration caught half way: the channel closes while the DAC already goes to 0xFF, so it is worth what
 * those cycles were worth that day. An ordinary stroke is too short to tell; a step of it moves a stroke
 * of 2600 units by ~33. By camera (serpentina, the first Zero, zero 86, 2026-12-19): the last of 15 lines
 * was 2 to 12 units off, another number every minute; with this, the same within half a unit, and the
 * two offsets above take it out. The next reset puts the card's back. On the UVMC2
 * (zero 74) the same 15 lines fell 75 units; with this and the PiTrex's numbers, 1 to 2. */
volatile int uvm2_bent_zero = 1;

/* uvm2_bent_min_gap: the least gap bent gives any write (0 on every board). 1 makes the UVMC2
 * write as the PiTrex does, two cycles a command (cost max(1 + gap, 2)): a test of whether the
 * write timing is what moves Y's offset between the two cartridges (95 vs -15, same console). */
volatile uint32_t uvm2_bent_min_gap;
/* times a segment ran into the piece guard and was finished with one straight piece (a test) */
volatile uint32_t uvm2_bent_guard_hits;
static uint32_t bent_gap(uint32_t gap)
{
    return gap < uvm2_bent_min_gap ? uvm2_bent_min_gap : gap;
}
static uint32_t bent_write_cycles(uint32_t gap)
{
    const uint32_t c = 1u + bent_gap(gap);
    return c < UVM2_CMD_MIN_CYCLES ? UVM2_CMD_MIN_CYCLES : c;
}
#define bent_emit(reg, val, gap) uvm2_emit_raw((reg), (val), bent_gap(gap))

/* uvm2_bent_smooth: the points are taken as samples of a smooth path, not as a polyline --
 * a Catmull-Rom curve through them, resampled every BENT_SMOOTH_STEP units (closed paths wrap).
 * Why: ENCAJE's wave is sampled every 4 units, its trough a vertex that turns 28 degrees, and
 * bent follows a polyline exactly (by height, Y at one pace to the vertex and back) -- the
 * console showed the crest and the trough as corners (2026-12-17). Smoothed, an extreme becomes
 * a flat stretch with Y nearly still, as a circle's top is. On the console (ENCAJE, UVMC2,
 * 2026-12-17) the wave's crest and trough came out round and the stadium and the rounded
 * rectangle as before -- once the tangents were weighted by length and a rounding could no
 * longer lock X negative (posahead, below). 0 = the points as a polyline. */
volatile int uvm2_bent_smooth;   /* 0 since the curves are bezier, baked with decimals (2026-12-17) */
#define BENT_SMOOTH_STEP 1.5f
static int bent_smooth(const float *x, const float *y, int n, float *ox, float *oy, int max)
{
    const int closed = n > 3 && __builtin_fabsf(x[0] - x[n - 1]) + __builtin_fabsf(y[0] - y[n - 1]) < 1e-3f;
    float len = 0.f;
    for (int i = 0; i + 1 < n; i++)
        len += __builtin_sqrtf((x[i + 1] - x[i]) * (x[i + 1] - x[i]) + (y[i + 1] - y[i]) * (y[i + 1] - y[i]));
    float step = BENT_SMOOTH_STEP;
    if (len / step > (float)(max - n - 1)) step = len / (float)(max - n - 1);
    int m = 0;
    for (int i = 0; i + 1 < n; i++) {
        /* neighbours: wrapped for a closed path (its last point is its first), else the ends repeated */
        const int i0 = i > 0 ? i - 1 : (closed ? n - 2 : 0);
        const int i3 = i + 2 < n ? i + 2 : (closed ? 1 : n - 1);
        const float x0 = x[i0], y0 = y[i0], x1 = x[i], y1 = y[i], x2 = x[i + 1], y2 = y[i + 1], x3 = x[i3], y3 = y[i3];
        /* tangents weighted by the lengths on each side (a Hermite curve): with the plain
         * Catmull-Rom one, a long straight side next to short ones (the stadium's 46-unit sides
         * against its 4-unit arcs) took a tangent as long as the side and bulged -- the stadium
         * stopped closing and the rectangle's corners came out square on the console */
        const float l = __builtin_sqrtf((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
        const float l0 = __builtin_sqrtf((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
        const float l3 = __builtin_sqrtf((x3 - x2) * (x3 - x2) + (y3 - y2) * (y3 - y2));
        const float w1 = l0 + l > 1e-6f ? l / (l0 + l) : 0.f, w2 = l + l3 > 1e-6f ? l / (l + l3) : 0.f;
        const float mx1 = (x2 - x0) * w1, my1 = (y2 - y0) * w1, mx2 = (x3 - x1) * w2, my2 = (y3 - y1) * w2;
        int k = (int)(l / step + 0.999f);
        if (k < 1) k = 1;
        for (int j = 0; j < k && m < max - 1; j++) {
            const float t = (float)j / (float)k, t2 = t * t, t3 = t2 * t;
            const float h00 = 2.f * t3 - 3.f * t2 + 1.f, h10 = t3 - 2.f * t2 + t, h01 = -2.f * t3 + 3.f * t2, h11 = t3 - t2;
            ox[m] = h00 * x1 + h10 * mx1 + h01 * x2 + h11 * mx2;
            oy[m] = h00 * y1 + h10 * my1 + h01 * y2 + h11 * my2;
            m++;
        }
    }
    ox[m] = x[n - 1], oy[m] = y[n - 1], m++;
    return m;
}

/* The jump to a curve's start (x, y: the point as it was given), the beam already out, and the zero
 * reference the curve runs on. (*ax, *ay), the same point turned: where the beam really is */
static __attribute__((noinline, optimize("Os"))) void bent_start(float x, float y, float kx, float ky, float *ax, float *ay)
{
    const float scale = DRAW_SCALE ? (float)DRAW_SCALE : CURVE_SCALE;
    uvm2_draw_penup();
    uvm2_draw_move_abs_q4(curve_round(x * 16.f), curve_round(y * 16.f));

    /* where the beam is, units: where the jump really left it, its rates being whole numbers, and
     * not where it was asked to go -- up to half a unit, another in every frame. The ledger (parked:
     * vx_debt_park) has it since the last zero. */
    {
        int32_t ex = 0, ey = 0;
        vx_debt_unpark();
        vx_debt_take(1, 1, 8, &ex, &ey);            /* in 1/256 of a unit */
        vx_debt_park();
        *ax -= (float)ex / 256.f * scale / kx, *ay -= (float)ey / 256.f * scale / ky;
    }
    if (uvm2_bent_zero) {                           /* the beam blanked and the ramp stopped: the DAC is free */
        bent_emit(UVM2_VIA_PORTA, 0u, 0);
        bent_emit(UVM2_VIA_PORTB, 0x83u, 0);        /* the channel chosen with the mux shut */
        bent_emit(UVM2_VIA_PORTB, 0x82u, BENT_HOLD_CYCLES);
        bent_emit(UVM2_VIA_PORTB, 0x83u, 0);
        bent_emit(UVM2_VIA_PORTB, 0x81u, 0);
    }
}

/* After a curve, the beam out: the console as the SDK's strokes expect it */
static __attribute__((noinline, optimize("Os"))) void bent_finish(void)
{
    if (uvm2_bent_zero) {
        /* THE CARD'S ZERO BACK, WHOLE, before the reset. The curve loaded DAC 0 into the zero
         * reference (above), and uvm2_draw_reset only catches it half way to the card's value --
         * which is what the calibration was set against, but starting from where the LAST reset
         * left it, not from 0. From 0 the first stroke after a curve ran on another zero: the
         * menu's first row of text, drawn after its curves, sloped down to the right against a
         * straight line drawn under it, and only that row (Zero 2, ZERO 6, 2026-12-21). */
        bent_emit(UVM2_VIA_PORTA, (uint8_t)uvm2_zero_offset, 0);
        bent_emit(UVM2_VIA_PORTB, 0x83u, 0);
        bent_emit(UVM2_VIA_PORTB, 0x82u, BENT_HOLD_CYCLES);
        bent_emit(UVM2_VIA_PORTB, 0x83u, 0);
        bent_emit(UVM2_VIA_PORTB, 0x81u, 0);
    }
    vx_t1cl_forget();
    uvm2_draw_invalidate();
    uvm2_draw_reset();
    curve_beam(0, 0);
    s_rezero_owed = 1;
}

/* 1: every curve by fast_draw, after this function. THE DEFAULT WHERE IT HAS BEEN MEASURED, one board at a time,
 * as every number of these curves: the PiTrex, both of its boards (2026-12-31, by camera; uvm2_bent_fast_xneg has
 * what it took). Slug's title, frames a second: the first Zero 29.5 -> 36.7, the Zero 2 37.6 -> 48.6. The UVMC2 has
 * been seen with it in one game (2027-01-01, steady), not measured: there it is uvm2_draw_curves_fast's to ask for. */
#ifdef UVM2_PITREX
volatile int uvm2_bent_fast = 1;
#else
volatile int uvm2_bent_fast;
#endif
static int fast_draw(const float *xi, const float *yi, float *px, float *py, int n, float kx, float ky, float *best, int16_t *from);
int uvm2_draw_bent(const float *xi, const float *yi, int n)
{
    if (n < 2) return 0;
    if (n > BENT_MAX) n = BENT_MAX;
    static float sx[BENT_MAX], sy[BENT_MAX];
    if (uvm2_bent_smooth && n > 2) {
        n = bent_smooth(xi, yi, n, sx, sy, BENT_MAX);
        xi = sx, yi = sy;
    }
    /* static: ~16 KB, and a game's stack is 2 KB (StackSize 0x800) -- on the stack this ran over
     * it and the UVMC2 froze before the first frame (2026-12-17). Drawing is one core's job. */
    static float px[BENT_MAX], py[BENT_MAX], cum[BENT_MAX];
    for (int i = 0; i < n; i++) {
        px[i] = s_rotate ? yi[i] : xi[i];
        py[i] = s_rotate ? -xi[i] : yi[i];
        cum[i] = i ? cum[i - 1] + __builtin_sqrtf((px[i] - px[i - 1]) * (px[i] - px[i - 1]) +
                                                  (py[i] - py[i - 1]) * (py[i] - py[i - 1])) : 0.f;
    }
    if (cum[n - 1] < 0.5f) return 0;

    /* a piece: ORA=X, T1CL, T1CH + its wait, in real cycles */
    const float P = (float)(bent_write_cycles(0) * 2u + bent_write_cycles(BENT_PIECE_WAIT));
    const float scale = DRAW_SCALE ? (float)DRAW_SCALE : CURVE_SCALE;
    float kx = scale, ky = scale;                   /* code x cycles per unit */
    if (s_stage_on) kx *= (float)s_stage_wq / 65536.f, ky *= (float)s_stage_hq / 65536.f;
    kx /= 1.f + uvm2_bent_gain_x * 0.01f, ky /= 1.f + uvm2_bent_gain_y * 0.01f;
    const float step = UVM2_CURVE_STEP * (uvm2_bent_speed > 0.25f ? uvm2_bent_speed : 0.25f);   /* units a piece: speed and brightness */
    const float ox = BENT_OFF_X, oy = BENT_OFF_Y;
    const float lean = (1.f - ox) * P / (step * kx);        /* X's least leftward move a unit of Y, locked negative */
    static int16_t lend[BENT_MAX];                          /* below: THE STRAIGHT STRETCHES */
    if (uvm2_bent_fast && BEAM_VIA_SR) return fast_draw(xi, yi, px, py, n, kx, ky, cum, lend);

    /* THE SEGMENTS: [a, b] point indices, steep or flat */
    static int sa[BENT_SEG_MAX], sb[BENT_SEG_MAX], steep[BENT_SEG_MAX];
    int ns = 0;
    /* THE STRAIGHT STRETCHES first (uvm2_curve_straight): FLAT runs of points on one line, within
     * uvm2_curve_straight_tol of the chord, at least 3 pieces long. Each is a segment of its own,
     * drawn by length (flat) whatever its angle, in long pieces (sP below); the segments around
     * stop at its ends. lend[k]: the stretch's last point if one starts at k, else -1. */
    for (int k = 0; k < n; k++) lend[k] = -1;
    if (uvm2_curve_straight) {
        int i = 0;
        while (i < n - 1) {
            int j = i + 1, best = -1;
            while (j < n) {
                const float cx = px[j] - px[i], cy = py[j] - py[i], cl = __builtin_sqrtf(cx * cx + cy * cy);
                /* A flat line within the tolerance t of this point cannot leave it this high: stop.
                 * Without it a vertical stretch of L points was walked L^3 times, only to be turned
                 * down for being steep: seven lines down the screen took 100 ms to work out on the
                 * first Zero, 10 frames a second with the beam needing 8 ms (2026-12-19). */
                const float t = uvm2_curve_straight_tol;
                if (__builtin_fabsf(cy) > (__builtin_fabsf(cx) + t) / BENT_STEEP + t) break;
                int ok = cl > 1e-3f;
                for (int k = i + 1; ok && k < j; k++)
                    ok = __builtin_fabsf((px[k] - px[i]) * cy - (py[k] - py[i]) * cx) / cl <= uvm2_curve_straight_tol;
                if (!ok) break;
                best = j++;
            }
            /* only a FLAT line: a steep one stays in its by-height segment, Y written once with
             * the corners on either side (ENCAJE's rectangle: its right side cut out of that
             * segment left a notch at the top-right corner's join, 2026-12-17) */
            const int flat_line = best > i && __builtin_fabsf(px[best] - px[i]) > BENT_STEEP * __builtin_fabsf(py[best] - py[i]);
            if (flat_line && cum[best] - cum[i] >= 3.f * step) { lend[i] = (int16_t)best; i = best; }
            else i++;
        }
    }
    {
        int a = 0;
        while (a < n - 1 && ns < BENT_SEG_MAX) {
            if (lend[a] > a) {
                sa[ns] = a, sb[ns] = lend[a], steep[ns] = 0, ns++;
#ifdef UVM2_HOST
                if (getenv("BENT_DEBUG")) fprintf(stderr, "seg %d: line  pts %d..%d (%.1f,%.1f)->(%.1f,%.1f)\n", ns - 1, a, lend[a], px[a], py[a], px[lend[a]], py[lend[a]]);
#endif
                a = lend[a];
                continue;
            }
            const float dx0 = px[a + 1] - px[a], dy0 = py[a + 1] - py[a];
            const int st = __builtin_fabsf(dx0) <= BENT_STEEP * __builtin_fabsf(dy0);
            const int ysg = dy0 > 0.f, xneg = dx0 < 0.f;
            int b = a + 1;
            /* a segment that starts rightwards, goes left and then RIGHT AGAIN is cut where it
             * turns: rule 2 lets X go negative once, so the piece loop (posahead) held X at 0 all
             * along the leftward part and drew it as a straight vertical -- Bad Apple's dresses
             * came out as tubes and its scythe folded on itself (2026-12-19). Not for a hair:
             * BENT_TURN units each way. */
            float xtop = px[a] > px[b] ? px[a] : px[b], xlow = px[b];
            int low = b;
            /* RULE 2's lean (BENT_LOCK): px plus what the lean takes; a beam locked on the negative
             * side never sees it grow */
            float lockq = px[b] + lean * __builtin_fabsf(py[b] - py[a]);
            int lockb = b;
            float lockleft = px[a] - px[b];                  /* how far left it has gone by then */
            while (b < n - 1) {
                if (lend[b] > b) break;                          /* a straight stretch starts here */
                const float dx = px[b + 1] - px[b], dy = py[b + 1] - py[b];
                if (__builtin_fabsf(dx) + __builtin_fabsf(dy) < 1e-4f) { b++; continue; }
                /* a steep segment carries on while Y keeps its way and X can still follow
                 * (BENT_STEEP_MAX); a flat one while the chord holds (below). Cutting at every
                 * steep/flat flip made a corner a row of 1-piece segments, each join a mark on
                 * the tube: dashes round the stadium's ends (2026-12-17). */
                if (st && __builtin_fabsf(dx) > BENT_STEEP_MAX * __builtin_fabsf(dy)) break;
                if (st && (dy > 0.f) != ysg) break;              /* by height: Y keeps its direction */
                if (xneg && dx > 1e-4f) break;                   /* rule 2: no X from - to + */
                if (px[b + 1] > xtop) xtop = xlow = px[b + 1], low = b + 1;
                else if (px[b + 1] < xlow) xlow = px[b + 1], low = b + 1;
                if (xtop - xlow > BENT_TURN && px[b + 1] - xlow > BENT_TURN) { b = low; break; }
                if (st) {
                    const float q = px[b + 1] + lean * __builtin_fabsf(py[b + 1] - py[a]);
                    /* from where it turns left: still at its rightmost, the lock has not begun. Kept
                     * from the segment's start, a path going right first and left later was never
                     * cut, and was drawn straight down and then across (a Bad Apple frame, 18 units) */
                    if (q < lockq || xtop - px[b + 1] <= BENT_LOCK) lockq = q, lockb = b + 1, lockleft = xtop - px[b + 1];
                    else if (q - lockq > BENT_LOCK && lockleft > BENT_LOCK) { b = lockb; break; }
                }
                if (!st) {                                       /* by length: within BENT_TOL of the chord */
                    const float L = cum[b + 1] - cum[a];
                    int ok = 1;
                    for (int k = a + 1; k <= b; k++) {
                        const float f = (cum[k] - cum[a]) / L;
                        if (__builtin_fabsf(py[a] + (py[b + 1] - py[a]) * f - py[k]) > BENT_TOL) { ok = 0; break; }
                    }
                    if (!ok) break;
                }
                b++;
            }
            sa[ns] = a, sb[ns] = b, steep[ns] = st, ns++;
#ifdef UVM2_HOST
            if (getenv("BENT_DEBUG")) fprintf(stderr, "seg %d: %s pts %d..%d (%.1f,%.1f)->(%.1f,%.1f)\n", ns - 1, st ? "steep" : "flat ", a, b, px[a], py[a], px[b], py[b]);
#endif
            a = b;
        }
    }

    /* EACH SEGMENT'S Y CODE, AND WHICH JOINS NEED NO STOP. A join can change Y with the ramp
     * running when the DAC goes X -> Y -> X without a step from a negative code to one >= 0 --
     * the step that makes the sign pulse (~2.2 us on the second console, 0.67 on the first). That
     * is: the last X of the segment before, the new Y and the first X of the new segment all
     * negative, or all >= 0. Up-right and down-left moves join so; up-left and down-right stop.
     * On the console (ENCAJE, UVMC2, 2026-12-17) against every join stopping: both close, and
     * the running joins' corners look better -- once their window was short (BENT_RUN_WINDOW). */
    static uint8_t syc[BENT_SEG_MAX];
    static int8_t snp[BENT_SEG_MAX], sneg0[BENT_SEG_MAX], sneg1[BENT_SEG_MAX], srun[BENT_SEG_MAX];
    /* sP[g]: a piece's cycles in segment g. P, except on a STRAIGHT flat segment (every point
     * within uvm2_curve_straight_tol of the chord): there Y and X never change along it, so it is
     * drawn in as few pieces as T1 allows, each up to BENT_LONG_PIECE cycles -- a draw_line's
     * cost, not a write every P cycles (ENCAJE's rectangle: 12 pieces of the same X on its top). */
    static float sP[BENT_SEG_MAX];
    for (int g = 0; g < ns; g++) {
        const int a = sa[g], b = sb[g];
        const float L = cum[b] - cum[a];
        int np = (int)(L / step + 0.999f);
        if (np < 1) np = 1;
        if (np > 127) np = 127;
        sP[g] = P;
        if (lend[a] == b && np > 1) {
            {
                const float tt = (float)np * P;
                const int nl = (int)(tt / BENT_LONG_PIECE + 0.999f);
                sP[g] = (float)(int)(tt / (float)nl + 0.5f), np = nl;   /* whole cycles: what is emitted */
            }
        }
        snp[g] = (int8_t)np;
        /* Y's code: the time np pieces take, Y over it */
        float vy = (py[b] - py[a]) * ky / ((float)np * sP[g]);
        if (steep[g]) {
            /* by height: slow enough that X can follow the steepest point */
            float maxr = 0.f;
            for (int k = a; k < b; k++) {
                const float dy = __builtin_fabsf(py[k + 1] - py[k]);
                if (dy > 1e-4f) { const float r = __builtin_fabsf(px[k + 1] - px[k]) / dy; if (r > maxr) maxr = r; }
            }
            const float vmax = BENT_XMAX / (maxr > 1e-3f ? maxr : 1e-3f);
            if (__builtin_fabsf(vy) > vmax) vy = vy > 0.f ? vmax : -vmax;
            /* and a PIECE spans |vy| P / ky units of Y: X must cover the widest X the path takes
             * within any such span, not only between two points. With points 1.5 units apart
             * (uvm2_bent_smooth) a corner's last piece took ~8 units of X in one of Y -- X capped
             * at BENT_XMAX, lagged, and the rounded rectangle's corner came out square (2026-12-17) */
            for (int it = 0; it < 4; it++) {
                const float h = __builtin_fabsf(vy) * P / ky;
                /* the widest X within any window of h units of Y: Y is monotonic along a steep
                 * segment, so the window slides, and its X span comes from two monotonic queues
                 * -- linear. The pair loop it replaced was quadratic and took most of ENCAJE's
                 * flower (36 petals of ~100 points: ~15 ms a frame on the UVMC2, 2026-12-17). */
                static int16_t qmax[BENT_MAX], qmin[BENT_MAX];
                int hx = 0, tx_ = 0, hn = 0, tn = 0, j = a;
                float dxm = 0.f;
                for (int k = a; k < b; k++) {
                    while (j <= b && __builtin_fabsf(py[j] - py[k]) <= h + 1e-4f) {
                        while (tx_ > hx && px[qmax[tx_ - 1]] <= px[j]) tx_--;
                        qmax[tx_++] = (int16_t)j;
                        while (tn > hn && px[qmin[tn - 1]] >= px[j]) tn--;
                        qmin[tn++] = (int16_t)j;
                        j++;
                    }
                    while (hx < tx_ && qmax[hx] < k) hx++;
                    while (hn < tn && qmin[hn] < k) hn++;
                    if (hx < tx_ && hn < tn) {
                        const float d = px[qmax[hx]] - px[qmin[hn]];
                        if (d > dxm) dxm = d;
                    }
                }
                const float need = dxm * kx / P;
                if (need <= BENT_XMAX) break;
                vy *= BENT_XMAX / need;
            }
        }
        if (steep[g]) {
            /* no faster than the shortest segment there is can stop at its end */
            const float vstop = __builtin_fabsf(py[b] - py[a]) * ky / (2.f * (float)bent_write_cycles(0) + 2.f + BENT_RAMP_TAIL);
            if (__builtin_fabsf(vy) > vstop) vy = vy > 0.f ? vstop : -vstop;
        }
        uint8_t yc = curve_clip(vy - oy);
        if (steep[g]) {
            /* by height, Y MUST move the segment's way: with DAC code 0 moving oy, a slow
             * descent rounded to a code that climbs (vy -0.1 -> code -2 -> +0.1) and the piece
             * loop never reached the end (the UVMC2 froze, 2026-12-17) */
            const int up = py[b] > py[a];
            int c = (int)(int8_t)yc;
            while (up ? (float)c + oy < 1.f : (float)c + oy > -1.f) c += up ? 1 : -1;
            yc = curve_clip((float)c);
        }
        syc[g] = yc;
        /* X's sign at the segment's two ends: the first and the last move that has an X */
        int s0 = 0, s1 = 0;
        for (int k = a; k < b; k++) { const float d = px[k + 1] - px[k]; if (__builtin_fabsf(d) > 1e-4f) { s0 = d < 0.f; break; } }
        for (int k = b; k > a; k--) { const float d = px[k] - px[k - 1]; if (__builtin_fabsf(d) > 1e-4f) { s1 = d < 0.f; break; } }
        /* ... but X that has gone left ends left (rule 2), whatever a hair to the right at the very
         * end says: taken as + to +, a whole side 18 units leftwards ran with X held at 0
         * (2026-12-19) */
        float top = px[a];
        for (int k = a + 1; k <= b && !s1; k++) {
            if (px[k] > top) top = px[k];
            if (top - px[k] > BENT_TURN) s1 = 1;
        }
        sneg0[g] = (int8_t)s0, sneg1[g] = (int8_t)s1;
    }
    for (int g = 0; g < ns; g++) {
        const int yneg = (int8_t)syc[g] < 0;
        srun[g] = (int8_t)(g > 0 && sneg1[g - 1] == yneg && sneg0[g] == yneg
                          && uvm2_bent_joins > (yneg ? 1 : 0));
#ifdef UVM2_HOST
        if (getenv("BENT_DEBUG")) fprintf(stderr, "seg %d: Y %d np %d X %s..%s %s\n", g, (int)(int8_t)syc[g], snp[g], sneg0[g] ? "-" : "+", sneg1[g] ? "-" : "+", srun[g] ? "JOINS RUNNING" : "starts stopped");
#endif
    }

    /* THE BRIGHTNESS BY SPEED (uvm2_bent_speed_z): a by-height segment runs Y as slow as its
     * flattest point needs, the whole of it -- ENCAJE's stadium ends at ~25 codes against ~70 on
     * its sides, three times the light. Z can only change where the ramp is stopped (the DAC is
     * free then), so each run of segments from one stop to the next gets one Z: the one asked for,
     * times the run's mean speed over a by-length segment's (step / P). Nothing is added: the Z
     * goes in at stops that were there already, the beam blanked. */
    static uint8_t gz[BENT_SEG_MAX];
    /* zq: the brightness to draw at. s_z can read INT_MIN, "unknown": core 1 calls
     * uvm2_draw_invalidate after its input read in an idle gap, while core 0 may be building
     * this very list. Cast to a byte that drew ENCAJE's bezier knot at Z 0 -- the list fine, the
     * tube black (the console's list read back over USB, 2026-12-17). Unknown: the last asked
     * for, written at the first segment (gz != zcur). */
    const int zq = s_z >= 0 ? s_z : s_z_last;
    if (uvm2_bent_speed_z && zq > 0) {
        const float vref = step / P;                /* units a cycle, a by-length segment */
        int g0 = 0;
        while (g0 < ns) {
            int g1 = g0 + 1;
            while (g1 < ns && srun[g1]) g1++;
            float Ls = 0.f, Ts = 0.f;
            for (int g = g0; g < g1; g++) {
                const float L = cum[sb[g]] - cum[sa[g]];
                float T = (float)snp[g] * sP[g];
                if (steep[g]) {
                    const float vy_ = __builtin_fabsf((float)(int8_t)syc[g] + oy);
                    if (vy_ > 1e-3f) T = __builtin_fabsf(py[sb[g]] - py[sa[g]]) * ky / vy_;
                }
                Ls += L, Ts += T;
            }
            float f = Ts > 1e-3f ? (Ls / Ts) / vref : 1.f;
            if (f > 1.f) f = 1.f;
            if (f < 0.25f) f = 0.25f;
            const int z = (int)((float)zq * f + 0.5f);
            for (int g = g0; g < g1; g++) gz[g] = (uint8_t)z;
            g0 = g1;
        }
    } else for (int g = 0; g < ns; g++) gz[g] = (uint8_t)zq;
    int zcur = s_z;

    extend_stroke_t1ch();
    curve_beam(0, UVM2_CURVE_BLANK);
    float ax = px[0], ay = py[0];                   /* where the beam is, units */
    bent_start(xi[0], yi[0], kx, ky, &ax, &ay);
    const int dim = uvm2_bent_end_dim < 100 && zq > 0;
    int zdim = dim ? (zq * (uvm2_bent_end_dim < 0 ? 0 : uvm2_bent_end_dim) + 50) / 100 : zq, zlow = 0;
    int dac_neg = 0;                                /* the DAC's last code was negative */
    int pieces = 0;
    float vyr_prev = 0.f;                           /* Y's velocity in the hold, codes */
    uint32_t lit_for = 0;                           /* cycles since the beam was lit: BENT_SR_BUSY */
    for (int g = 0; g < ns; g++) {
        const int a = sa[g], b = sb[g];
        const float L = cum[b] - cum[a];
        const int np = snp[g];
        const float Pg = sP[g];                     /* this segment's piece, cycles */
        uint8_t yc = syc[g];
        if (!steep[g]) {
            /* a flat segment's Y from where the beam IS, not from the path's point: after a
             * running join the steep segment before ends up to a piece past its end (its last
             * piece cannot be cut short), and a chord drawn from the path's point carried that
             * offset all along -- ENCAJE's left figure closed 2.8 off in the simulator. The sign
             * stays the one the join was chosen for. */
            const int yneg = (int8_t)yc < 0;
            int c = curve_round((py[b] - ay) * ky / ((float)np * Pg) - oy);
            if (yneg && c > -1) c = -1;
            if (!yneg && c < 0) c = 0;
            yc = curve_clip((float)c);
        }
        const int run_in = srun[g], run_out = g + 1 < ns && srun[g + 1];
        float held = (float)(int8_t)yc;             /* what the hold ends with, codes */
        if (run_in && uvm2_bent_left > 0.f) {       /* uvm2_bent_left */
            const float left = uvm2_bent_left * 0.01f, old = (vyr_prev - oy) * left;
            const int yneg = (int8_t)yc < 0, up = py[b] > py[a];
            int c = curve_round((held - old) / (1.f - left));
            if (yneg && c > -1) c = -1;             /* the sign the join was chosen for */
            if (!yneg && c < 0) c = 0;
            /* by height, Y must still move the segment's way */
            if (steep[g]) while (c > -127 && c < 127 && (up ? (float)c * (1.f - left) + old + oy < 1.f
                                                            : (float)c * (1.f - left) + old + oy > -1.f)) c += up ? 1 : -1;
            yc = curve_clip((float)c);
            held = (float)(int8_t)yc * (1.f - left) + old;
        }
        const float vyr = held + oy;                /* what Y really moves, codes */
        /* RULE 2: X may go from >= 0 to < 0 inside a segment, never back (the cut saw to that);
         * a segment that joins running keeps its X on the join's side at that end */
        int xneg_now = run_in ? sneg0[g] : 0;
        const int xpos_all = !sneg0[g] && !sneg1[g] && (run_in || run_out);
        int first = !run_in;

        if (!run_in && (zlow || gz[g] != zcur)) {
            /* Z for this run of segments (or back up after a dimmed stop), the beam blanked and
             * the ramp stopped */
            bent_emit(UVM2_VIA_PORTA, gz[g], 0);
            bent_emit(UVM2_VIA_PORTB, 0x84u, BENT_Z_HOLD);
            bent_emit(UVM2_VIA_PORTB, 0x81u, 0);
            zlow = 0, zcur = gz[g];
        }
        if (!run_in) {
            /* RULE 1: the ramp is stopped here (the start, or the last segment ran out and
             * blanked). Y into the hold, connected longer than the pulse a crossing could make. */
            bent_emit(UVM2_VIA_PORTA, yc, 0);
            bent_emit(UVM2_VIA_PORTB, 0x80u, BENT_HOLD_CYCLES);
            bent_emit(UVM2_VIA_PORTB, 0x81u, 0);
            dac_neg = (int8_t)yc < 0;
        } else {
            /* A RUNNING JOIN: the ramp goes on (T1 re-armed at 255 by the last piece), Y goes to
             * the DAC and into the hold with the same window as a stopped one. Meanwhile X
             * integrates the DAC -- the new Y -- and Y's hold moves from the old velocity to the
             * new with its time constant. Both go into the model; the next pieces aim at the path
             * from where the model says the beam is, so the window is a known detour. No sign
             * step: the join was chosen for it. */
            const float w = (float)(bent_write_cycles(0) + bent_write_cycles(BENT_RUN_WINDOW) + bent_write_cycles(0));
            bent_emit(UVM2_VIA_PORTA, yc, 0);
            bent_emit(UVM2_VIA_PORTB, 0x80u, BENT_RUN_WINDOW);
            bent_emit(UVM2_VIA_PORTB, 0x81u, 0);
            dac_neg = (int8_t)yc < 0;
            const float tau = BENT_HOLD_TAU;
            const float t_old = (float)bent_write_cycles(0) + tau;   /* the old Y, until the hold turns */
            ax += (bent_x((float)(int8_t)yc) + ox) * w / kx;
            ay += (vyr_prev * t_old + vyr * (w - t_old)) / ky;
        }

        /* posahead[k]: the path from point k to the segment's end still goes right somewhere.
         * Then X may not go negative here, whatever a rounding asks: RULE 2 would lock it there
         * and the rest of the segment could not turn right. With the points smoothed
         * (uvm2_bent_smooth) a straight side bowed a hair outwards, the segment after its
         * outermost point began with X ~0, rounded to -1 and stayed -1 down the side and
         * through the corner: the rounded rectangle's corner came out square (the console's
         * list, read back over USB, 2026-12-17). */
        static uint8_t posahead[BENT_MAX];
        /* (a turn right of more than BENT_TURN, as the cut above: a hair's right somewhere ahead
         * held X at 0 down a whole side, 2026-12-19) */
        posahead[b] = 0;
        float ahead = px[b];                        /* the rightmost point from here on */
        float aheadq = px[b] + lean * __builtin_fabsf(py[b] - py[a]);       /* the same with the lean: BENT_LOCK */
        for (int q = b - 1; q >= a; q--) {
            const float pq = px[q] + lean * __builtin_fabsf(py[q] - py[a]);
            posahead[q] = (uint8_t)(posahead[q + 1] || ahead - px[q] > BENT_TURN || (steep[g] && aheadq - pq > BENT_LOCK));
            if (px[q] > ahead) ahead = px[q];
            if (pq > aheadq) aheadq = pq;
        }
        float carry = 0.f;
        int last_xc = 1000;                         /* the X code written last in this segment */
        float s_at = cum[a];
        int k = a;                                   /* the path's segment being followed */
        /* the guard: twice the pieces this segment needs, and some. It was 4 np + 64 (np from the
         * segment's LENGTH): a by-height segment that goes nearly flat somewhere runs Y slowly
         * and needs many more pieces than its length says -- the guard cut it short and drew its
         * rest as ONE straight piece. ABISAL's tentacles flickered straight now and then; the
         * counter below read 6 cuts in ~45 s of play (UVMC2, 2026-12-17). */
        int need = np;
        if (steep[g] && __builtin_fabsf(vyr) > 1e-3f) {
            const float q = __builtin_fabsf(py[b] - py[a]) * ky / (__builtin_fabsf(vyr) * P);
            need = q > 4000.f ? 4000 : (int)q + 1;
        }
        const int guard_max = 2 * need + 64;
        const float last_min = 2.f * (float)bent_write_cycles(0) + 2.f + BENT_RAMP_TAIL;   /* the shortest last piece */
        for (int guard = 0;; guard++) {
            /* where this piece should end */
            float tx, ty, T = steep[g] ? P : Pg;
            int last = guard >= guard_max;           /* never hang a frame on a model gone wrong */
            if (last && guard == guard_max) uvm2_bent_guard_hits++;
            if (last) {
                tx = px[b], ty = py[b];
            } else if (steep[g]) {
                ty = ay + vyr * P / ky;
                const int up = py[b] > py[a];
                const float rem = (py[b] - ay) * ky / vyr;       /* cycles to the end, at Y's pace */
                /* a stopped end: the last piece takes what is left, whole. A remainder too short
                 * to be a piece of its own goes with this one -- drawn apart it lasted its least
                 * and ran past the end, up to 1.5 units, or not, by a hair that changed with the
                 * frame. A running join's last piece cannot be shorter than P but it can be LONGER:
                 * the ramp is armed for 255 and the piece ends when the next is written. So it too
                 * takes the whole remainder, less the old Y's last cycles after the join begins.
                 * As plain P it ran up to 3 units past the end, or not, by where the pieces fell:
                 * one turn in four of serpentina's came out in a point (2026-12-19). */
                const float after = (float)bent_write_cycles(0) + BENT_HOLD_TAU;
                if (run_out ? rem - after < 2.f * P : rem < P + last_min) {
                    if (!run_out) T = rem, ty = py[b];
                    else if (rem - after > P) T = (float)(int)(rem - after + 0.5f);
                    tx = px[b], last = 1;
                } else {
                    while (k < b - 1 && (up ? py[k + 1] < ty : py[k + 1] > ty)) k++;
                    const float d = py[k + 1] - py[k], f = __builtin_fabsf(d) > 1e-6f ? (ty - py[k]) / d : 1.f;
                    tx = px[k] + (px[k + 1] - px[k]) * f;
                }
            } else {
                s_at += L / (float)np;
                if (s_at >= cum[b] - 1e-3f) {
                    s_at = cum[b], last = 1;
                }
                while (k < b - 1 && cum[k + 1] < s_at) k++;
                const float l = cum[k + 1] - cum[k], f = l > 1e-6f ? (s_at - cum[k]) / l : 1.f;
                tx = px[k] + (px[k + 1] - px[k]) * f;
                ty = ay + vyr * Pg / ky;             /* Y moves at its code's pace, the chord's */
            }
            /* WHAT THE PIECE REALLY LASTS. It begins at its ORA: T1CL and T1CH come `lead` cycles
             * later (nothing, for the first: its ORA is written with the ramp stopped) and a
             * stopping one ends T1 cycles and the ramp's tail after that. T1 counts whole cycles, so
             * the model does too. Until 2026-12-19 the lead was taken as 1 cycle a write (the PiTrex
             * takes 2), left out of the first piece and of the last, and the half cycles were lost:
             * up to 0.7 units in Y and 1.7 in X a segment that nobody made up for. An outline of 57
             * segments ended 10 units from its start, another distance every frame: Bad Apple's witch
             * did not close and its castle, still in the recording, jumped as a block. */
            const int stop = last && !run_out;       /* the ramp ends with this piece */
            const float lead = first ? 0.f : 2.f * (float)bent_write_cycles(0);
            int32_t t1l = 255;
            float Tm = T;
            if (stop) {
                t1l = (int32_t)(T - BENT_RAMP_TAIL - lead + 0.5f);
                if (t1l < 2) t1l = 2;
                if (t1l > 255) t1l = 255;
                Tm = (float)t1l + BENT_RAMP_TAIL + lead;
            }
            float want = (tx - ax) * kx / Tm - ox + carry;
            if (want < 0.f) want /= 1.f + uvm2_bent_xneg * 0.01f;
            int c = curve_round(want);
            if (!last && !xneg_now && posahead[k] && c < 0) c = 0;   /* the path turns right again: stay >= 0 */
            if (xneg_now && c > -1) c = -1;          /* RULE 2: once negative, negative */
            if (xpos_all && c < 0) c = 0;            /* and a + segment that joins running stays + */
            if (c < 0) xneg_now = 1;
            if (c > BENT_XMAX) c = (int)BENT_XMAX;
            if (c < -BENT_XMAX) c = -(int)BENT_XMAX;
            const uint8_t xc = (uint8_t)(int8_t)c;
            carry = want - (float)c;
            if (carry > 2.f) carry = 2.f; else if (carry < -2.f) carry = -2.f;
            const int crosses = dac_neg && c >= 0;
            /* the same X as the piece before: not written again, its cycle given to T1CL so the
             * piece keeps its length (a steep line's pieces all carry one X) */
            const int same_x = !first && (int)c == last_xc;
            if (!same_x) bent_emit(UVM2_VIA_PORTA, xc, first && crosses ? BENT_SIGN_PULSE_CYCLES : 0u);
            last_xc = c;
            dac_neg = c < 0;
            const uint32_t t1 = (uint32_t)t1l;
            bent_emit(UVM2_VIA_T1CL, t1 & 0xFFu, same_x ? 2u * bent_write_cycles(0) - 1u : 0u);
            const uint32_t lit = bent_end_lit((float)c, vyr);
            const uint32_t longer = steep[g] && !stop && T > P ? (uint32_t)(T - P + 0.5f) : 0u;   /* a running join's last piece */
            if (first) {
                bent_emit(UVM2_VIA_T1CH, 0, 1);
                /* T1CH (2 cycles) and the beam write (1 + gap) make this piece, Pg: the next one
                 * begins at its ORA. A one-piece segment waits its whole ramp here. */
                if (stop && BEAM_VIA_SR) {
                    const uint32_t on = t1 + (dim ? 1u : lit);
                    uvm2_emit_raw(UVM2_VIA_SR, bent_sr_pattern(on), on < BENT_SR_BUSY ? BENT_SR_BUSY : on);
                    s_beam_on = 1;
                } else
                    curve_beam(1, stop ? t1 + (dim ? 1u : lit) : (uint32_t)(Pg + 0.5f) - 3u + longer);   /* Pg <= BENT_LONG_PIECE */
                lit_for = (uint32_t)(Pg + 0.5f) - 2u + longer;
                first = 0;
            } else if (stop) {
                uint32_t wait = t1 + (dim ? 2u : lit + 1u);
                lit_for += 2u * bent_write_cycles(0);
                if (lit_for + wait < BENT_SR_BUSY) wait = BENT_SR_BUSY - lit_for;
                bent_emit(UVM2_VIA_T1CH, 0, wait);
            } else if (Pg <= P + 0.5f) {
                bent_emit(UVM2_VIA_T1CH, 0, BENT_PIECE_WAIT + longer);
                lit_for += (uint32_t)(P + 0.5f) + longer;
            } else {
                /* a long piece: its time spent re-arming T1 (two writes) without touching the DAC */
                int32_t left = (int32_t)(Pg + 0.5f) - (int32_t)(P - (float)BENT_PIECE_WAIT);
                while (left > (int32_t)BENT_LONG_PIECE) {
                    bent_emit(UVM2_VIA_T1CH, 0, BENT_LONG_PIECE - 2u * bent_write_cycles(0));
                    bent_emit(UVM2_VIA_T1CL, 255u, 0);
                    left -= (int32_t)BENT_LONG_PIECE;
                }
                bent_emit(UVM2_VIA_T1CH, 0, (uint32_t)(left > 1 ? left : 1));
            }
#ifdef UVM2_HOST
            if (getenv("BENT_DEBUG")) fprintf(stderr, "   piece seg %d T %.1f X %d (want %.1f) Y %d -> model (%.1f,%.1f) aim (%.1f,%.1f)%s\n", g, T, c, want, (int)(int8_t)yc, ax + ((float)c + ox) * T / kx, ay + vyr * T / ky, tx, ty, last ? (stop ? " LAST" : " LAST->running join") : "");
#endif
            ax += (bent_x((float)c) + ox) * Tm / kx;
            ay += vyr * Tm / ky;
            pieces++;
            if (last) break;
        }
        vyr_prev = vyr;
        if (!run_out && dim) {
            /* THE STOP DIMMED (uvm2_bent_end_dim): the ramp has stopped, so the DAC is free --
             * Z down to dim % for the beam's last arrival, as long as BENT_END_LIT in all */
            const uint32_t zw = BENT_END_LIT > 2u * bent_write_cycles(0) + 1u ? BENT_END_LIT - 2u * bent_write_cycles(0) - 1u : 1u;
            bent_emit(UVM2_VIA_PORTA, (uint8_t)zdim, 0);
            bent_emit(UVM2_VIA_PORTB, 0x84u, zw);
            bent_emit(UVM2_VIA_PORTB, 0x81u, 0);
            zlow = 1;
        }
        /* the ramp has run out (the last T1CH waited it): blank, and the next segment starts */
        if (!run_out) curve_beam(0, 2u);
    }
    s_portb = 0x81u;
    if (zlow || zcur != s_z) s_z_stale = 1;         /* the path ended at another Z: the next set_z rewrites */
    bent_finish();
    return pieces;
}

/* FAST CURVES (uvm2_draw_curves_fast): uvm2_draw_bent's path by its two rules, with its stops where they
 * cost least. With uvm2_bent_fast at 0 every curve is drawn exactly as before.
 * By Alberto Nanini.
 *
 * Where a curve's time goes: a circle of radius 40 on the UVMC2 (tools/uvm2_curve_cost). As above it takes
 * 1544 cycles, and in 803 of them the beam is moving; along the 43 straight strokes that make one as round
 * it moves for 468. A steep segment runs at the Y its flattest point allows, and goes on to where X needs
 * four times Y's speed (uvm2_bent_steep_max): each side of the circle is one segment, its Y at 28 to 44
 * codes. Cutting it sooner is one more stop, and from a ramp's end to the next one's start there are 37
 * cycles: the beam arrives, goes out, Y loads, X loads. So, here:
 *
 *  1. WHERE TO STOP IS WORKED OUT, not met on the way (fast_cut): the least time in which the beam can
 *     be at each point of the path, over every segment that may end there. A side is cut where a stop
 *     costs less than going on that slowly.
 *  2. Y IS WRITTEN 4 CYCLES AFTER T1 RUNS OUT, as between two chained strokes (uvm2_bent_fast_wait): the
 *     ramp has shut by then (BENT_RAMP_TAIL), and only the light is still arriving. The hold's window and
 *     the sign's pulse are waited for as above. The light takes ONE write of the shift register, while Y
 *     loads: its bits hold the end of one segment (bent_end_lit) and the start of the next. 20 cycles in
 *     place of 37.
 *  3. T1 IS ARMED ONCE A SEGMENT, and a change of X is one write, not three.
 *
 * The same circle: 949 cycles, 437 of them moving, and one stop more. Every number that was measured on a
 * console (tail, hold, pulse, offsets, end of the light) is used as it is above, but one: uvm2_bent_fast_xneg. */
/* per cent MORE that a negative X moves the beam than a positive one, in a fast curve (uvm2_bent_xneg is 0.3, for the
 * other way). By camera, the first Zero, 2026-12-31: at 0.3 every circle, of radius 8 to 38 and drawn either way round,
 * ended to the left of where it began, by ~2 units the largest; at 2.7 all close. A whole picture held still (Slug's
 * title) against the same one drawn the other way: 1.21 pixels apart on average at 0.3, 0.64 at 2.7, 1.08 at 4.3.
 * Not it: uvm2_bent_fast_wait, 4 to 11, changes nothing; the tail is best at 2.9 and Y's offset at 0, as they were;
 * X's offset at -0.65 closes the circles too, and slants long straight sides more. Why it is another number: open. */
volatile float uvm2_bent_fast_xneg = 2.7f;
static float fast_x(float code) { return code < 0.f ? code * (1.f + uvm2_bent_fast_xneg * 0.01f) : code; }
/* segments drawn this way. It only counts up: at 0 it never ran */
volatile uint32_t uvm2_bent_fast_segs;
/* codes: the most that X and Y are asked for. Lower is slower, and brighter */
volatile int uvm2_bent_fast_codes = (int)BENT_XMAX;
/* cycles that fast_cut counts for a stop over those it takes (17 on the UVMC2, 21 on a PiTrex): fewer stops,
 * fewer dots, a longer curve. By 200 random paths of a kind: at 0, circles have 12.5 stops where above they
 * have 10; at 20, 10.6 for 1.5% more time; at 60, 8.9 for 9% more */
volatile int uvm2_bent_fast_stop = 20;
/* cycles from T1 running out to the next Y: 4, as between two chained strokes (vectrex-draw emit.rs). Were the
 * ramp still open by then, X would take a step of the new Y: a hook at every stop. Then this has to be higher */
volatile int uvm2_bent_fast_wait = 4;

/* cycles from one look at X to the next: 2.75 units at BENT_XMAX, where a piece above is up to 4.5 */
#define FAST_PIECE  4
/* the same on a straight segment, where X changes only for its rounding: half a code for so long is 0.08 units */
#define FAST_LINE   24
/* |dx/dy| a by-height segment may reach: uvm2_bent_steep_max's first value. Y's code is still ~7 */
#define FAST_STEEP  16.f
/* the tangent of the sharpest turn drawn without a stop: 45 degrees, as uvm2_curve_corner */
#define FAST_CORNER 1.f
/* units a point may be off the line its neighbors make, and be left out: 0.06, which the camera could not tell
 * from 0.12 (uvm2_bent_tol) */
#define FAST_THIN   (0.5f * BENT_TOL)
/* cycles: the longest segment (T1 counts 255 in one byte) and the shortest, as above */
#define FAST_LONG   250.f
#define FAST_SHORT  (2.f + BENT_RAMP_TAIL)
/* cycles into a ramp when the beam is lit. Above they are 4, at half the speed: as far, gone dark */
#define FAST_LIGHT  2u
/* cycles: 2700 units, so a coordinate gone wrong. It must not hang a frame */
#define FAST_MOST   4000

/* fast_cut is where the processor's time goes, and stays at -O3. The rest took 8 KB of SRAM so, its loops
 * unrolled, and takes 3 */
#define FAST_SMALL __attribute__((noinline, optimize("Os"))) static

/* THE STRAIGHT LINES from a point that pass within `tol` of every point after it: the ones between two
 * directions, l and r, which each new point brings closer. far: how far the last point was, squared.
 * fast_fan is 1 if a line to (cx, cy) is one of them, and then that point is one more to pass by. One
 * look a point, where trying the chord against all the points before would be one look for each. */
typedef struct { float lx, ly, rx, ry, far; } fast_fan_t;
static inline __attribute__((always_inline)) int fast_fan(fast_fan_t *f, float cx, float cy, float tol)
{
    const float d2 = cx * cx + cy * cy;
    if (d2 <= f->far || cx * f->ly < cy * f->lx || f->rx * cy < f->ry * cx) return 0;
    f->far = d2;
    if (d2 > tol * tol) {
        const float s = __builtin_sqrtf(d2 - tol * tol);
        const float lx = cx * s - cy * tol, ly = cy * s + cx * tol, rx = cx * s + cy * tol, ry = cy * s - cx * tol;
        const int none = f->lx == 0.f && f->ly == 0.f;
        if (none || lx * f->ly > ly * f->lx) f->lx = lx, f->ly = ly;
        if (none || f->rx * ry > f->ry * rx) f->rx = rx, f->ry = ry;
    }
    return 1;
}

/* The points that say nothing are left out: those within FAST_THIN of the line between their neighbors, and
 * one on top of another. A bezier comes with a point every 1.5 units, and on a circle of radius 40 every
 * second one is enough. Returns how many are left. */
FAST_SMALL int fast_thin(float *px, float *py, int n)
{
    const fast_fan_t whole = { 0.f, 0.f, 0.f, 0.f, FAST_THIN * FAST_THIN };
    fast_fan_t f = whole;
    int m = 0, passed = 0;                          /* the last one kept; whether there are more after it */
    for (int i = 1; i < n; ) {
        if (fast_fan(&f, px[i] - px[m], py[i] - py[m], FAST_THIN)) passed = 1, i++;
        else if (!passed) i++;                      /* on top of the one kept */
        else m++, px[m] = px[i - 1], py[m] = py[i - 1], f = whole, passed = 0;   /* the path bends there. Again, from there */
    }
    if (passed || !m) m++;
    px[m] = px[n - 1], py[m] = py[n - 1];
    return m + 1;
}

/* THE CHEAPEST WAY ALONG THE PATH. best[k]: the least cycles in which the beam can be at point k.
 * from[k], on the way: where the segment that ends at k begins; on return: where the one that begins at k
 * ends. Times 2, and 1 more if it is drawn by length, one straight line.
 * A segment stops being tried as soon as it costs a whole stop more than the best way to where it has got:
 * from there on, stopping there is as good. So the time to work it out grows with the points, not with
 * their square. */
static void fast_cut(const float *px, const float *py, int n, float kx, float ky, float *best, int16_t *from)
{
    const float v = (float)uvm2_bent_fast_codes, wc = (float)bent_write_cycles(0);
    /* from T1 running out to the next T1CH: the wait, Y, its window, X, T1CL */
    const float stop = (float)(uvm2_bent_fast_wait + uvm2_bent_fast_stop) + (float)bent_write_cycles(BENT_HOLD_CYCLES) + 4.f * wc - BENT_RAMP_TAIL;
    const float sign = (float)bent_write_cycles(BENT_SIGN_PULSE_CYCLES) - wc;       /* and X >= 0 after a negative Y */
    const float lean = (1.f - BENT_OFF_X) / (v * kx), enough = 0.99f * stop;
    best[0] = 0.f;
    for (int i = 1; i < n; i++) best[i] = 1e9f, from[i] = (int16_t)(i * 2 - 1);
    for (int i = 0; i < n - 1; i++) {
        const float here = best[i] + stop;
        /* by length: while every point the line passes is within BENT_TOL of it */
        fast_fan_t f = { 0.f, 0.f, 0.f, 0.f, 0.f };
        for (int j = i + 1; j < n; j++) {
            const float dx = px[j] - px[i], dy = py[j] - py[i], w = __builtin_fabsf(dx) * kx, h = __builtin_fabsf(dy) * ky;
            float t = (w > h ? w : h) / v;
            if ((!fast_fan(&f, dx, dy, BENT_TOL) || t > FAST_LONG) && j > i + 1) break;
            t = here + (dy >= 0.f || dx < 0.f ? 0.f : sign) + (t < FAST_SHORT ? FAST_SHORT : t);
            if (t < best[j]) best[j] = t, from[j] = (int16_t)(i * 2 + 1);
            else if (t > best[j] + enough) break;
        }
        /* by height: Y at one speed, the one X needs at the flattest point (most: X's speed over Y's) */
        const int up = py[i + 1] > py[i];
        const float start = here + (up || px[i + 1] < px[i] ? 0.f : sign);
        float most = 1.f, high = 0.f, top = px[i], low = px[i], lock = 1e9f, bx = 0.f, by = 0.f;
        for (int j = i + 1; j < n; j++) {
            const float dx = px[j] - px[j - 1], dy = py[j] - py[j - 1], w = __builtin_fabsf(dx) * kx, h = __builtin_fabsf(dy) * ky;
            if ((dy > 0.f) != up || w > FAST_STEEP * h) break;                       /* Y keeps its way, and X can follow */
            if (j > i + 1 && __builtin_fabsf(bx * dy - by * dx) > FAST_CORNER * (bx * dx + by * dy)) break;
            bx = dx, by = dy;
            if (w > most * h) most = w / h;
            if (px[j] < low) low = px[j];
            else if (top - low > BENT_TURN && px[j] - low > BENT_TURN) break;        /* rule 2: left, and right again */
            if (px[j] > top) top = low = px[j];
            high += h;
            const float q = px[j] + lean * most * high;                              /* rule 2's lean: BENT_LOCK */
            if (q < lock || top - px[j] <= BENT_LOCK) lock = q;
            else if (q - lock > BENT_LOCK) break;
            float t = high * most / v;
            if (t > FAST_LONG) break;
            t = start + (t < FAST_SHORT ? FAST_SHORT : t);
            if (t < best[j]) best[j] = t, from[j] = (int16_t)(i * 2);
            else if (t > best[j] + enough) break;
        }
    }
    for (int j = n - 1, f = from[j]; j > 0; ) {     /* back along it, turning it round */
        const int i = f >> 1, before = i ? from[i] : 0;
        from[i] = (int16_t)(j * 2 + (f & 1));
        j = i, f = before;
    }
}

/* T1 and Y's code for a segment that has dy (codes x cycles) to go and needs `need` / v cycles: both are whole
 * numbers, so of the eight shortest times the one that ends nearest, a cycle more being worth 0.02 units */
FAST_SMALL int fast_ramp(float need, float dy, float ky, int *yc)
{
    const float cycles = need / (float)uvm2_bent_fast_codes - BENT_RAMP_TAIL + 0.999f;
    int first = cycles < 2.f ? 2 : (int)cycles, t1;
    float least = 1e30f;
    if (!(cycles < (float)FAST_MOST)) first = FAST_MOST, uvm2_bent_guard_hits++;
    t1 = first, *yc = 0;
    for (int t = first; t < first + 8; t++) {
        const float T = (float)t + BENT_RAMP_TAIL;
        const int c = curve_round(dy / T - BENT_OFF_Y);
        const float off = __builtin_fabsf(((float)c + BENT_OFF_Y) * T - dy) + 0.02f * ky * (float)(t - first);
        if (off < least) least = off, t1 = t, *yc = c;
    }
    return t1;
}

/* RULE 2 in a by-height segment, at the speed it really runs at (fast_cut went by the speed up to each point,
 * and the whole segment runs at its slowest). lean: X's least leftward move a unit of Y, locked negative.
 * Returns b, or the point to cut it at: where a beam gone negative could not follow the path any more,
 * as above. A quarter more than BENT_LOCK, or T1's rounding would cut what fast_cut had let through.
 * *right: up to this point X may not go negative yet, because the path goes right again or so straight on that
 * the lean would show -- but not past where it leaves its rightmost for good. */
FAST_SMALL int fast_rule2(const float *px, const float *py, int a, int b, float lean, int *right)
{
    float top = px[a], lock = 1e9f;
    int turn = a, low = a;
    for (int k = a + 1; k <= b; k++) {
        const float q = px[k] + lean * __builtin_fabsf(py[k] - py[a]);
        if (px[k] > top) top = px[k];
        if (top - px[k] <= BENT_LOCK) turn = low = k, lock = q;
        else if (q < lock) low = k, lock = q;
        else if (q - lock > 1.25f * BENT_LOCK && low > a) return low;
    }
    float ahead = px[b], aheadq = px[b] + lean * __builtin_fabsf(py[b] - py[a]);
    *right = a - 1;
    for (int k = b - 1; k >= a; k--) {
        const float q = px[k] + lean * __builtin_fabsf(py[k] - py[a]);
        if (ahead - px[k] > BENT_TURN || aheadq - q > BENT_LOCK) { *right = k < turn ? k : turn; break; }
        if (px[k] > ahead) ahead = px[k];
        if (q > aheadq) aheadq = q;
    }
    return b;
}

/* The segments of fast_cut, the beam dark and at (ax, ay). Returns the pieces drawn */
FAST_SMALL int fast_run(const float *px, const float *py, int n, int16_t *to, float kx, float ky, float ax, float ay)
{
    const float ox = BENT_OFF_X, oy = BENT_OFF_Y;
    const uint32_t wc = bent_write_cycles(0), window = bent_write_cycles(BENT_HOLD_CYCLES), wait = (uint32_t)uvm2_bent_fast_wait;
    uint32_t lit = 0u;                              /* cycles the beam stays lit after T1 runs out */
    int pieces = 0;
    for (int a = 0, b; a < n - 1; a = b) {
        int line, t1, yc, right;
        for (;;) {
            b = to[a] >> 1;
            /* from where the beam IS, so that nothing adds up; and by height only if there is height left:
             * the segment before may have run a hair past its end */
            const float dx = (px[b] - ax) * kx, dy = (py[b] - ay) * ky, w = __builtin_fabsf(dx), h = __builtin_fabsf(dy);
            line = (to[a] & 1) || (py[b] > py[a] ? dy : -dy) < 0.1f * ky;
            float most = 1.f;
            for (int k = a; k < b && !line; k++) {
                const float wk = __builtin_fabsf(px[k + 1] - px[k]) * kx, hk = __builtin_fabsf(py[k + 1] - py[k]) * ky;
                if (wk > most * hk) most = wk / hk;
            }
            t1 = fast_ramp(line && w > h ? w : h * most, dy, ky, &yc);
            right = a - 1;
            if (!yc) line = 1;
            if (line) break;
            const int cut = fast_rule2(px, py, a, b, (1.f - ox) / __builtin_fabsf((float)yc + oy) * ky / kx, &right);
            if (cut == b) break;
            to[cut] = to[a], to[a] = (int16_t)(cut * 2);        /* and what is left is the next one */
        }
        const float T = (float)t1 + BENT_RAMP_TAIL, vy = (float)yc + oy;
        const int up = py[b] > py[a], step = line ? FAST_LINE : FAST_PIECE;
        uint32_t reg = UVM2_VIA_T1CH, val = 0u;     /* the last write: it goes out when it is known how long it stays */
        int since = 0, was = 0, xneg = 0, k = a;
        for (int now = 0, last = 0; !last; now += step) {
            /* the piece that begins `now` cycles into the ramp: X for the beam to be, at its end, where the path
             * is at the height it will have then. The last one ends the segment, and takes what is left */
            const float rest = T - (float)now;
            last = rest < 1.5f * (float)step + 1.f;
            const float len = last ? rest : (float)step;
            float tx = px[b];
            if (!last && line) tx = ax + (px[b] - ax) * len / rest;
            else if (!last) {
                const float ty = ay + vy * len / ky;
                while (k < b - 1 && (up ? py[k + 1] < ty : py[k + 1] > ty)) k++;
                const float f = (ty - py[k]) / (py[k + 1] - py[k]);
                tx = px[k] + (px[k + 1] - px[k]) * (f < 0.f ? 0.f : f > 1.f ? 1.f : f);
            }
            float want = (tx - ax) * kx / len - ox;
            if (want < 0.f) want /= 1.f + uvm2_bent_fast_xneg * 0.01f;
            int c = curve_round(want);
            if (xneg && c > -1) c = -1;                              /* RULE 2: once negative, negative */
            if (!xneg && c < 0 && !last && k <= right) c = 0;        /* and not before it may */
            if (c > 127 || c < -127) c = c > 0 ? 127 : -127, uvm2_curve_clipped++;
            if (c < 0) xneg = 1;
            if (!now) {
                /* THE STOP (2., above). X >= 0 after a negative Y waits for the sign's pulse */
                const uint32_t pulse = yc < 0 && c >= 0 ? BENT_SIGN_PULSE_CYCLES : 0u;
                /* the shift register gives a bit every 2 cycles from 2 cycles after its write, the top one
                 * first, and holds the last. That one, always 1, comes out 16 cycles after the write, and is to
                 * come FAST_LIGHT after T1CH: so the write is `at` cycles into Y's window. The other seven are
                 * the end of the segment before */
                uint32_t at = window + 2u * wc + bent_write_cycles(pulse) + FAST_LIGHT - 16u, light = 1u;
                if (at + wc > window) at = window - wc;
                for (uint32_t i = 0; i < 7u; i++) if (wait + wc + at + 2u + 2u * i < lit) light |= 0x80u >> i;
                bent_emit(UVM2_VIA_PORTA, (uint8_t)yc, 0);
                bent_emit(UVM2_VIA_PORTB, 0x80u, at - 1u);
                bent_emit(UVM2_VIA_SR, light, window - at - 1u);
                bent_emit(UVM2_VIA_PORTB, 0x81u, 0);
                bent_emit(UVM2_VIA_PORTA, (uint8_t)c, pulse);
                bent_emit(UVM2_VIA_T1CL, (uint32_t)t1 & 0xFFu, 0);
                val = (uint32_t)t1 >> 8;            /* 0, but for two points farther apart than one byte of T1 */
            } else if (c != was) {
                bent_emit(reg, val, (uint32_t)(now - since) - 1u);
                reg = UVM2_VIA_PORTA, val = (uint8_t)c, since = now;
            }
            was = c;
            ax += (fast_x((float)c) + ox) * len / kx;
            ay += vy * len / ky;
            pieces++;
        }
        /* T1 runs out, and after the wait comes the next Y. At the path's end the beam is waited for and goes
         * out as above. Either way the light's next write comes 20 cycles or more after its last: no closer
         * than BENT_SR_BUSY, whatever T1 */
        lit = bent_end_lit((float)was, vy) + 4u;
        bent_emit(reg, val, (uint32_t)(t1 - since) + (b == n - 1 ? lit - 2u : wait) - 1u);
        uvm2_bent_fast_segs++;
    }
    curve_beam(0, 2u);
    return pieces;
}

/* uvm2_draw_bent's curve, its points already the tube's (px, py), drawn this way. best and from: tables
 * that uvm2_draw_bent has no use for then */
FAST_SMALL int fast_draw(const float *xi, const float *yi, float *px, float *py, int n, float kx, float ky, float *best, int16_t *from)
{
    n = fast_thin(px, py, n);
    fast_cut(px, py, n, kx, ky, best, from);
    if (s_beam_on) {                                /* a beam that is out already is not waited for */
        extend_stroke_t1ch();
        curve_beam(0, UVM2_CURVE_BLANK);
    }
    float ax = px[0], ay = py[0];
    bent_start(xi[0], yi[0], kx, ky, &ax, &ay);
    const int z = s_z >= 0 ? s_z : s_z_last;        /* zq, above, and why */
    if (z != s_z) {
        bent_emit(UVM2_VIA_PORTA, (uint8_t)z, 0);
        bent_emit(UVM2_VIA_PORTB, 0x84u, BENT_Z_HOLD);
        bent_emit(UVM2_VIA_PORTB, 0x81u, 0);
        s_z_stale = 1;
    }
    const int pieces = fast_run(px, py, n, from, kx, ky, ax, ay);
    s_portb = 0x81u;
    bent_finish();
    return pieces;
}

/* Y RUNS (uvm2_curve_runs): Pole Position's way made general. Every piece rewrites X, as
 * uvm2_draw_xonly does; Y is rewritten ONLY when the one held would land more than uvm2_curve_ytol
 * units off the path by the piece's end -- a run of constant Y velocity, then the next. A
 * curve that goes on down or up at a steady rate is one run (xonly exactly); a circle is a few
 * runs at its sides and short ones round its top and bottom. Only the pieces that write Y carry
 * the window (X integrating the new Y while it is on the DAC, ~3 cycles for a positive Y and ~13
 * for a negative one on the UVMC2 -- uvm2_curve_win, uvm2_curve_wneg), so what was an error on
 * every piece is now one at a few places. Why: uvm2_draw_curve wrote Y on every piece, and on the
 * UVMC2 every piece paid the window: diagonals, ripple, open figures (2026-12-16); the same shapes
 * through uvm2_draw_xonly came out right. The path is tracked in TIME: each piece asks for where
 * the beam should be when it ends, from where it is, so the rounding and the runs' held Y never
 * add up. Under test (1 on the UVMC2, 0 on the PiTrex: uvm2_draw_curve as it was). */
#ifdef UVM2_PITREX
volatile int uvm2_curve_runs;
#else
volatile int uvm2_curve_runs = 1;
#endif
volatile float uvm2_curve_ytol = 0.5f;     /* units the held Y may land off before it is rewritten */
volatile float uvm2_curve_ylook = 1.f;
volatile float uvm2_curve_ypiece = 100.f;
/* RUNS' OWN CONSTANTS, EACH MEASURED ALONE on the UVMC2 (tramos' probes, 2026-12-17: a ramp
 * per DAC code, the same Y rewritten N times inside one ramp, strokes of known length; scope on
 * the integrators IC303 pins 14 and 1, on the DAC IC304 pin 1 and on RAMP IC305 pin 6). Fitted
 * together, constants like these covered for one another: the window (WIN/WNEG) was the sign
 * bit's pulse in disguise, and every curve "fixed" one octant and broke another. Checked as a
 * whole on tools/uvm2_runs_replay.c, which plays the real list through these measurements and
 * matched the console within 0.6 units, and then on the console: every octant at radius 40
 * and 20 within ~2 units, as close as the same arcs drawn with strokes.
 *
 * off_x / off_y: what DAC code 0 really moves, in codes. X +0.84 (code c moves as c + 0.84 from
 *   -20 to +20); Y +2.1 (the hold adds its own to the DAC's).
 * cross: units X goes towards -X at every DAC step from a negative code to one >= 0, whether
 *   X to X, X to a new Y or a new Y to X: Q303 keeps the sign bit on ~0.67 us after PA7 falls
 *   and the DAC gives c - 128 meanwhile (IC304 pin 1: -9 to +9 read ~-50 for 0.5-0.75 us).
 *   Measured 1.35 with a fixed X and a fixed Y, either way round. ONLY BOOKED: the pieces after
 *   win it back at their own pace; given back by the piece's own code, a short piece took ~20
 *   codes at once, flipped sign and crossed again.
 * win / wneg: cycles added to the model's Y write (w) for the time the new Y stays on the DAC.
 *   Measured 3.33 us of a write that lengthens the ramp 3.75: the model's w as it is, both
 *   signs alike (0 and 0).
 * len: per cent on both velocities. The scale itself measured right (a unit is ~152 code x
 *   cycles, DRAW_SCALE); what this makes up is the model counting 4 cycles of writes per piece
 *   where the scope sees 3.1 -- worth ~8% on the short pieces runs uses. */
#ifdef UVM2_PITREX
volatile float uvm2_runs_off_x, uvm2_runs_off_y, uvm2_runs_cross, uvm2_runs_win, uvm2_runs_wneg;
volatile float uvm2_runs_len;
#else
volatile float uvm2_runs_off_x = 0.84f, uvm2_runs_off_y = 2.1f, uvm2_runs_cross = 1.35f;
volatile float uvm2_runs_win, uvm2_runs_wneg, uvm2_runs_len = 8.f;
#endif
/* uvm2_runs_yup / uvm2_runs_ydn: per cent added to the run-drawn curves' Y codes going up / down.
 * EMPIRICAL, cause not found: ENCAJE's stadium at the centre of the second UVMC2 console
 * (2026-12-18, scope on IC303 pins 14/1) went down 41 of 40 and up only 37 of 40, closing 4 low;
 * with the hold (C304) and the zero reference (C305) held still on the scope the Y integrator
 * still moved up to ~+0.3 u/us at a ramp's start, fading in ~150 us -- not the hold, not the
 * reference, not C312's memory (modelled; it does not close the stadium). Both start at 0:
 * tune them on the console against a closed figure (ENCAJE's knobs Y UP / Y DN). */
volatile float uvm2_runs_yup, uvm2_runs_ydn;
/* uvm2_runs_yonce: > 0 draws every STEEP stretch of a run-drawn curve with ONE Y write: Y at a
 * constant speed, the shape given by X alone, piece by piece, at the height the beam has reached.
 * A stretch is steep where Y keeps one direction and |dx/dy| stays under this value (4: within
 * ~76 degrees of vertical). Why (ENCAJE's stadium, 2026-12-18): RUNS rewrote Y every second piece
 * round a radius-20 arc, and in each rewrite's window the X integrator integrates the Y code on the
 * DAC -- the beam went left at -30 and the next X piece brought it back at +16..+33: the sides
 * rippled sideways. With one Y there is one window per stretch. 0: off. */
volatile float uvm2_runs_yonce;
/* uvm2_curve_straight: 1 draws a run-drawn curve's straight stretches as one piece each (see
 * THE STRAIGHT STRETCHES in curve_draw_runs); 0 cuts them into pieces as any other stretch */
volatile int uvm2_curve_straight = 1;
/* uvm2_curve_straight_tol: units a point may sit off the chord and still count as straight. Small:
 * only what IS a line -- at 0.25 an arc of radius 20 passed as chords of ~6 units, and ENCAJE's
 * stadium came out a polygon (2026-12-17) */
volatile float uvm2_curve_straight_tol = 0.02f;
/* uvm2_runs_ycross: codes the Y hold keeps LESS when a Y >= 0 is written after a negative X (the
 * sign pulse inside the hold's window). Scope on the integrators, second console, ENCAJE's
 * enc_probe (X -20, Y +20 rewritten N times in one ramp, 2026-12-17): Y lost 0.79 units a write
 * with ~85 cycles to the next, 0.52 with ~46 -- a velocity, ~0.0093-0.0113 units a cycle, x 152
 * = 1.4-1.7 codes. X lost nothing that way round. The console's: the first one's pulse is ~1/3. */
volatile float uvm2_runs_ycross = 1.5f;
volatile int uvm2_curve_ywrites_last;
/* uvm2_curve_keep 1 (a TEST): a run-drawn curve leaves the beam where it ends, with no re-zero */
volatile int uvm2_curve_keep;      /* Y writes in the last run-drawn curve (a probe) */

#define RUNS_MAX 256                        /* points of one run-drawn path (more: the old path) */

static int curve_draw_runs(const float *xi, const float *yi, int n)
{
    if (n < 2) return 0;
    /* the points on the tube's axes, and their running length */
    float px[RUNS_MAX], py[RUNS_MAX], cum[RUNS_MAX];
    if (n > RUNS_MAX) n = RUNS_MAX;
    for (int i = 0; i < n; i++) {
        px[i] = s_rotate ? yi[i] : xi[i];
        py[i] = s_rotate ? -xi[i] : yi[i];
        cum[i] = 0.f;
        if (i) {
            const float dx = px[i] - px[i - 1], dy = py[i] - py[i - 1];
            cum[i] = cum[i - 1] + __builtin_sqrtf(dx * dx + dy * dy);
        }
    }
    const float total = cum[n - 1];
    if (total < 0.5f) return 0;

    /* cycles: an X piece (ORA=X, T1CL, T1CH + wait), emitted without GAP as xonly's; a Y piece
     * adds ORA=Y and the mux on and off, with GAP, as uvm2_draw_curve's */
    const uint32_t wait = uvm2_xonly_wait;
    const uint32_t c0 = 1u < UVM2_CURVE_WRITE_CYCLES ? UVM2_CURVE_WRITE_CYCLES : 1u;
    const uint32_t cw = wait + 1u < UVM2_CURVE_WRITE_CYCLES ? UVM2_CURVE_WRITE_CYCLES : wait + 1u;
    const float Px = (float)(c0 + c0 + c0 + cw);
    /* the Y write's cycles as the model counts them, times uvm2_curve_ypiece: what they really
     * take against an X piece is not measured yet (a ROAD X piece took ~3 us on the scope where
     * 6.7 were modelled), and a wrong ratio between the two kinds of piece drifts the figure */
    const float w = (float)(curve_cost(0) + curve_cost(CURVE_MUX) + curve_cost(CURVE_MUXOFF))
                  * uvm2_curve_ypiece * 0.01f;
    const float Py = w + Px;
    const float scale = DRAW_SCALE ? (float)DRAW_SCALE : CURVE_SCALE;
    const float len = 1.f + uvm2_runs_len * 0.01f;
    float kx = scale * len, ky = scale * len;      /* codes x cycles per unit */
    if (s_stage_on) kx *= (float)s_stage_wq / 65536.f, ky *= (float)s_stage_hq / 65536.f;
    /* the beam as fast as uvm2_draw_curve's (UVM2_CURVE_STEP every Py), for the same brightness */
    const float step = UVM2_CURVE_STEP * Px / Py;  /* units an X piece advances */
    const float look = uvm2_curve_ylook;           /* pieces a new Y aims past its own */
    const float lcu = uvm2_runs_cross;             /* X's loss at a sign change, units */
    const float ox = uvm2_runs_off_x, oy = uvm2_runs_off_y;   /* what DAC 0 really gives, codes */

    int seg = 1;
#define RUNS_AT(sv, ox, oy) do { float s_ = (sv) > total ? total : (sv);                        \
        if (s_ < cum[seg - 1]) seg = 1;                                                       \
        while (seg < n - 1 && cum[seg] < s_) seg++;                                           \
        const float l_ = cum[seg] - cum[seg - 1], f_ = l_ > 1e-6f ? (s_ - cum[seg - 1]) / l_ : 1.f; \
        (ox) = px[seg - 1] + (px[seg] - px[seg - 1]) * f_;                                    \
        (oy) = py[seg - 1] + (py[seg] - py[seg - 1]) * f_; } while (0)

    float ax = px[0], ay = py[0];                  /* where the beam is (units) */
    float tx, ty;
    /* a new Y: the secant to 1 + look steps ahead, so it holds a while (model: a circle of 50
     * held 0.5 units writes Y on ~40% of its pieces, the error under a unit) */
    const float gup = 1.f + uvm2_runs_yup * 0.01f, gdn = 1.f + uvm2_runs_ydn * 0.01f;
#define RUNS_Y(s0, T, out) do { float qx_, qy_; RUNS_AT((s0) + step * (1.f + look), qx_, qy_); \
        float v_ = (qy_ - ay) * ky / ((T) + look * Px) - oy;                                   \
        (out) = curve_clip(v_ * (v_ + oy > 0.f ? gup : gdn)); } while (0)
    /* what a Y code really gives, the gain above taken back out: the model's own bookkeeping */
#define RUNS_YEFF(code) ((float)(int8_t)(code) / ((float)(int8_t)(code) + oy > 0.f ? gup : gdn))
    uint8_t yc;
    RUNS_Y(0.f, Px, yc);

    /* THE STEEP STRETCHES (uvm2_runs_yonce): [st_a, st_b) in running length, segments sa..sb-1,
     * and the one Y code each is drawn with */
#define RUNS_ST_MAX 8
    float st_a[RUNS_ST_MAX], st_b[RUNS_ST_MAX];
    int st_sa[RUNS_ST_MAX], st_sb[RUNS_ST_MAX];
    uint8_t st_code[RUNS_ST_MAX];
    int nst = 0;
    if (uvm2_runs_yonce > 0.f) {
        const float R = uvm2_runs_yonce;
        int i = 1;
        while (i < n && nst < RUNS_ST_MAX) {
            const float dy = py[i] - py[i - 1], dx = px[i] - px[i - 1];
            if (__builtin_fabsf(dy) < 1e-4f || __builtin_fabsf(dx) > R * __builtin_fabsf(dy)) { i++; continue; }
            const int sgn = dy > 0.f;
            int j = i;
            float maxr = 0.f;
            while (j < n) {
                const float ey = py[j] - py[j - 1], ex = px[j] - px[j - 1];
                if (__builtin_fabsf(ey) < 1e-4f || (ey > 0.f) != sgn || __builtin_fabsf(ex) > R * __builtin_fabsf(ey)) break;
                const float r = __builtin_fabsf(ex) / __builtin_fabsf(ey);
                if (r > maxr) maxr = r;
                j++;
            }
            /* segments i..j-1; worth it only over a few pieces */
            const float len_ = cum[j - 1] - cum[i - 1], dyt = py[j - 1] - py[i - 1];
            if (len_ >= 3.f * step) {
                /* the speed the run would have had (same time), slowed if X could not follow */
                float v = dyt * ky / (len_ / step * Px);
                const float vmax = 110.f / (maxr > 1e-3f ? maxr : 1e-3f);
                if (__builtin_fabsf(v) > vmax) v = v > 0.f ? vmax : -vmax;
                v -= oy;
                st_code[nst] = curve_clip(v * (v + oy > 0.f ? gup : gdn));
                st_a[nst] = cum[i - 1], st_b[nst] = cum[j - 1], st_sa[nst] = i, st_sb[nst] = j;
                nst++;
            }
            i = j;
        }
    }
    int kst = 0;

    /* THE STRAIGHT STRETCHES (uvm2_curve_straight): [ss_a, ss_b) in running length where the
     * points lie on one line, within uvm2_curve_straight_tol units of the chord, at least three pieces
     * long. Each is drawn as ONE piece, as a draw_line is: X and Y set once on entry and the ramp
     * left running to its end -- T1 re-armed without touching the DAC when it is longer than T1
     * counts. Why: cut into pieces of UVM2_CURVE_STEP, a straight side rewrote X every piece and Y
     * whenever the rounding drifted past uvm2_curve_ytol; every write on the DAC with the ramp
     * running moves the beam a little (the window) or a lot (a sign crossing: ~2 units of X on the
     * second console, scope on the integrators, 2026-12-17), where a draw_line touches nothing.
     * The stretch's duration is chosen so the bigger axis' code comes out whole: that axis lands
     * exactly, the other within half a code over the stretch, and the next pieces aim from there. */
#define RUNS_SS_MAX 8
#define RUNS_STRAIGHT_TOL uvm2_curve_straight_tol
    float ss_a[RUNS_SS_MAX], ss_b[RUNS_SS_MAX];
    int nss = 0;
    if (uvm2_curve_straight) {
        int i = 0;
        while (i < n - 1 && nss < RUNS_SS_MAX) {
            int j = i + 1, best = -1;
            while (j < n) {
                const float cx = px[j] - px[i], cy = py[j] - py[i], cl = __builtin_sqrtf(cx * cx + cy * cy);
                int ok = cl > 1e-3f;
                for (int k = i + 1; ok && k < j; k++)
                    ok = __builtin_fabsf((px[k] - px[i]) * cy - (py[k] - py[i]) * cx) / cl <= RUNS_STRAIGHT_TOL;
                if (!ok) break;
                best = j++;
            }
            if (best > i && cum[best] - cum[i] >= 3.f * step) {
                ss_a[nss] = cum[i], ss_b[nss] = cum[best], nss++;
                i = best;
            } else i++;
        }
    }
    int kss = 0;

    extend_stroke_t1ch();
    curve_beam(0, UVM2_CURVE_BLANK);
    uvm2_draw_penup();
    uvm2_draw_move_abs_q4(curve_round(xi[0] * 16.f), curve_round(yi[0] * 16.f));
    uvm2_emit_raw(UVM2_VIA_PORTA, yc, 0);
    uvm2_emit_raw(UVM2_VIA_PORTB, 0x80u, uvm2_curve_settle ? uvm2_curve_settle : 2u);
    uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, 0);

    float sdone = 0.f;
    float yb = 0.f;                                /* codes the held Y gives less (uvm2_runs_ycross) */
    int pieces = 0, prev_neg = 0, ywrites = 0;
    int32_t last_t1 = 2;
    while (sdone < total - 1e-3f && pieces < 2000) {
        while (kss < nss && sdone >= ss_b[kss] - 1e-3f) kss++;
        const int straight = kss < nss && sdone >= ss_a[kss] - 1e-3f;
        /* a piece before a straight stretch ends at its start */
        const float lim = kss < nss && !straight ? ss_a[kss] : total;
        const float rem = lim - sdone;
        const float frac = rem < step ? rem / step : 1.f;
        float T = Px * frac, s_end = sdone + step * frac;
        int ywrite;
        uint8_t ycn = yc;
        float xwin = 0.f, xtime = T, want;
        while (kst < nst && sdone >= st_b[kst] - 1e-3f) kst++;
        if (straight) {
            /* A STRAIGHT STRETCH, one piece to its end */
            s_end = ss_b[kss];
            RUNS_AT(s_end, tx, ty);
            const float dx = (tx - ax) * kx, dy = (ty - ay) * ky;    /* code x cycles to cover */
            const float T0 = (s_end - sdone) / step * Px;           /* at the curves' own speed */
            const float yh = RUNS_YEFF(yc) + oy - yb;               /* what the held Y gives */
            ywrite = __builtin_fabsf(ay + yh * T0 / ky - ty) > uvm2_curve_ytol;
            if (__builtin_fabsf(dy) >= __builtin_fabsf(dx)) {
                /* Y the bigger axis: its code whole, the time from it */
                if (ywrite) {
                    float v = (dy - yh * w) / (T0 - w) - oy;
                    ycn = curve_clip(v * (v + oy > 0.f ? gup : gdn));
                    const float yn = RUNS_YEFF(ycn) + oy;
                    T = __builtin_fabsf(yn) > 1e-3f ? w + (dy - yh * w) / yn : T0;
                } else {
                    T = __builtin_fabsf(yh) > 1e-3f ? dy / yh : T0;
                }
                if (!(T >= Px)) T = Px;
                if (T > 4000.f) T = 4000.f;
                if (ywrite) {
                    const float yv = (float)(int8_t)ycn;
                    xwin = (yv + ox) * (w + uvm2_runs_win + (yv < 0.f ? uvm2_runs_wneg : 0.f));
                    xtime = T - w;
                } else xtime = T;
                want = (dx - xwin) / xtime - ox;
            } else {
                /* X the bigger axis: its code whole, the time from it */
                if (ywrite) {
                    float v = (dy - yh * w) / (T0 - w) - oy;
                    ycn = curve_clip(v * (v + oy > 0.f ? gup : gdn));
                    const float yv = (float)(int8_t)ycn;
                    xwin = (yv + ox) * (w + uvm2_runs_win + (yv < 0.f ? uvm2_runs_wneg : 0.f));
                }
                const float wx = ywrite ? w : 0.f;
                const float c0x = (dx - xwin) / (T0 - wx) - ox;
                float cr = (float)curve_round(c0x);
                if (__builtin_fabsf(cr + ox) < 1e-3f) cr = c0x;
                T = wx + (dx - xwin) / (cr + ox);
                if (!(T >= Px)) T = Px;
                if (T > 4000.f) T = 4000.f;
                xtime = T - wx;
                want = (dx - xwin) / xtime - ox;
                if (ywrite) {
                    /* the minor axis from the time now fixed */
                    float v = (dy - yh * w) / (T - w) - oy;
                    ycn = curve_clip(v * (v + oy > 0.f ? gup : gdn));
                }
            }
        } else if (kst < nst && sdone >= st_a[kst] - 1e-3f) {
            /* IN A STEEP STRETCH: Y is the stretch's one code (written once, on entry); the
             * piece's end is where the curve reaches the height the beam will have */
            ywrite = yc != st_code[kst];
            ycn = st_code[kst];
            T = ywrite ? Py : Px;
            const float dyp = ywrite ? ((RUNS_YEFF(yc) + oy - yb) * w + (RUNS_YEFF(ycn) + oy) * (T - w)) / ky
                                     : (RUNS_YEFF(yc) + oy - yb) * T / ky;
            const float yend = py[st_sb[kst] - 1];
            float yt = ay + dyp;
            if ((dyp > 0.f && yt >= yend) || (dyp < 0.f && yt <= yend) || __builtin_fabsf(dyp) < 1e-4f) {
                /* the stretch ends inside this piece: shorten it to land on the end */
                if (!ywrite && __builtin_fabsf(dyp) > 1e-4f) {
                    float f = (yend - ay) / dyp;
                    if (f < 0.05f) f = 0.05f;
                    T *= f;
                }
                yt = yend;
                s_end = st_b[kst];
                tx = px[st_sb[kst] - 1], ty = yend;
            } else {
                /* the curve's point at height yt, inside the stretch (Y monotonic there) */
                int g = st_sa[kst];
                while (g < st_sb[kst] - 1 && ((dyp > 0.f) ? py[g] < yt : py[g] > yt)) g++;
                const float d_ = py[g] - py[g - 1], f_ = __builtin_fabsf(d_) > 1e-6f ? (yt - py[g - 1]) / d_ : 1.f;
                tx = px[g - 1] + (px[g] - px[g - 1]) * f_, ty = yt;
                s_end = cum[g - 1] + (cum[g] - cum[g - 1]) * f_;
            }
            if (s_end <= sdone) s_end = sdone + 1e-3f;
            if (ywrite) {
                const float yv = (float)(int8_t)ycn;
                xwin = (yv + ox) * (w + uvm2_runs_win + (yv < 0.f ? uvm2_runs_wneg : 0.f));
                xtime = T - w;
            } else xtime = T;
            want = ((tx - ax) * kx - xwin) / xtime - ox;
        } else {
        RUNS_AT(s_end, tx, ty);
        /* does the held Y still land within uvm2_curve_ytol units? */
        ywrite = __builtin_fabsf(ay + (RUNS_YEFF(yc) + oy - yb) * T / ky - ty) > uvm2_curve_ytol;
        xtime = T;
        if (ywrite) {
            /* a Y piece: longer; it advances less if X could not keep up with its window */
            static const float K[5] = { 1.f, 0.75f, 0.5f, 0.35f, 0.25f };
            for (int i = 0; i < 5; i++) {
                const float adv = step * K[i] < rem ? step * K[i] : rem;
                T = Py, s_end = sdone + adv;
                RUNS_AT(s_end, tx, ty);
                RUNS_Y(sdone, T, ycn);
                const float yv = (float)(int8_t)ycn;   /* the window's code; X sees it + its own 0 */
                xwin = (yv + ox) * (w + uvm2_runs_win + (yv < 0.f ? uvm2_runs_wneg : 0.f));
                xtime = T - w;
                want = ((tx - ax) * kx - xwin) / xtime - ox;
                if (want <= 110.f && want >= -110.f) break;
            }
        } else {
            want = (tx - ax) * kx / xtime - ox;
        }
        }
        /* a Y >= 0 written after a negative X: the sign pulse falls in the hold's window and the
         * hold keeps uvm2_runs_ycross codes less -- written that much higher, booked that much lower */
        const int ycross_b = ywrite && prev_neg && (int8_t)ycn >= 0;
        if (ycross_b && uvm2_runs_ycross > 0.f)
            ycn = curve_clip((float)((int8_t)ycn + curve_round(uvm2_runs_ycross)));
        const float ybn = ycross_b ? uvm2_runs_ycross : 0.f;
        const int last = s_end >= total - 1e-3f;
        /* the sign bit once (see uvm2_draw_xonly), and its loss given back */
        int c = (int)curve_round(want);
        if (prev_neg && c >= 0 && want < 1.f) c = -1;
        else if (!prev_neg && c < 0 && want > -1.f) c = 0;
        /* the sign bit's pulse (uvm2_runs_cross), booked: from the X before to this piece's new
         * Y, and from that Y to the new X -- or, with no Y write, from X to X */
        int crossings;
        /* X loses only when the pulse falls while X integrates: a negative Y back to X >= 0. A
         * negative X to a Y >= 0 puts it in the hold's window instead (above): X ~unchanged there,
         * scope on the integrators, second console (2026-12-17) */
        if (ywrite) crossings = ((int8_t)ycn < 0 && c >= 0);
        else crossings = prev_neg && c >= 0;
        const uint8_t xc = curve_clip((float)c);
        /* where that leaves the beam: X from its code (and the window), Y from the old code up
         * to the sampling (~w in) and the new one after */
        float gotx = (((float)(int8_t)xc + ox) * xtime + xwin) / kx;
        gotx -= (float)crossings * lcu;
        const float goty = ywrite
            ? ((RUNS_YEFF(yc) + oy - yb) * w + (RUNS_YEFF(ycn) + oy - ybn) * (T - w)) / ky
            : (RUNS_YEFF(yc) + oy - yb) * T / ky;
        ax += gotx, ay += goty;
        if (ywrite) yb = ybn;
        sdone = s_end;
        prev_neg = (int8_t)xc < 0;
        if (last) {
            last_t1 = (int32_t)(T + 0.5f) + uvm2_curve_tail;
            if (last_t1 < 2) last_t1 = 2;
            if (last_t1 > 255) last_t1 = 255;
        }
        if (straight && T > (float)(Px + 1u)) {
            /* the long piece: the DAC set once, then T1 re-armed every RUNS_REARM cycles until
             * the piece's time is spent; the last re-arm counts out the rest if the curve ends */
            if (ywrite) {
                uvm2_emit_raw(UVM2_VIA_PORTA, ycn, uvm2_curve_wgap);
                uvm2_emit_raw(UVM2_VIA_PORTB, 0x80u, CURVE_MUX + uvm2_curve_wgap);
                uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, CURVE_MUXOFF + uvm2_curve_wgap);
                uvm2_emit_raw(UVM2_VIA_PORTA, xc, uvm2_curve_wgap);
                yc = ycn;
                ywrites++;
            } else {
                uvm2_emit_raw(UVM2_VIA_PORTA, xc, 0);
            }
#define RUNS_REARM 200
            int32_t left = (int32_t)(xtime + 0.5f) - (int32_t)c0;   /* after ORA=X */
            int first_chunk = 1;
            while (1) {
                const int32_t chunk_cost = (int32_t)(c0 + c0);      /* T1CL, T1CH */
                int32_t span = left > RUNS_REARM + chunk_cost ? RUNS_REARM : left - chunk_cost;
                const int end_chunk = left <= RUNS_REARM + chunk_cost;
                if (span < 1) span = 1;
                uint32_t t1c = 255u;
                if (end_chunk && last) {
                    last_t1 = span + (int32_t)c0 + uvm2_curve_tail;
                    if (last_t1 < 2) last_t1 = 2;
                    if (last_t1 > 255) last_t1 = 255;
                    t1c = (uint32_t)last_t1;
                }
                uvm2_emit_raw(UVM2_VIA_T1CL, t1c & 0xFFu, 0);
                const uint32_t d = end_chunk && last ? wait : (uint32_t)span;
                if (pieces == 0 && first_chunk) {
                    uvm2_emit_raw(UVM2_VIA_T1CH, 0, 1);
                    curve_beam(1, d > 3u ? d - 3u : 0u);
                } else {
                    uvm2_emit_raw(UVM2_VIA_T1CH, 0, d);
                }
                first_chunk = 0;
                left -= chunk_cost + span;
                if (end_chunk) break;
            }
#undef RUNS_REARM
            pieces++;
            if (last) break;
            continue;
        }
        const uint32_t t1 = last ? (uint32_t)last_t1 : 255u;
        if (ywrite) {
            uvm2_emit_raw(UVM2_VIA_PORTA, ycn, uvm2_curve_wgap);
            uvm2_emit_raw(UVM2_VIA_PORTB, 0x80u, CURVE_MUX + uvm2_curve_wgap);
            uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, CURVE_MUXOFF + uvm2_curve_wgap);
            uvm2_emit_raw(UVM2_VIA_PORTA, xc, uvm2_curve_wgap);
            yc = ycn;
            ywrites++;
        } else {
            uvm2_emit_raw(UVM2_VIA_PORTA, xc, 0);
        }
        uvm2_emit_raw(UVM2_VIA_T1CL, t1 & 0xFFu, 0);
        if (pieces == 0) {
            uvm2_emit_raw(UVM2_VIA_T1CH, t1 >> 8, 1);
            curve_beam(1, wait > 3u ? wait - 3u : 0u);
        } else {
            uvm2_emit_raw(UVM2_VIA_T1CH, t1 >> 8, wait);
        }
        pieces++;
        if (last) break;
    }
#undef RUNS_Y
#undef RUNS_YEFF
#undef RUNS_ST_MAX
#undef RUNS_SS_MAX
#undef RUNS_STRAIGHT_TOL
#undef RUNS_AT
    {
        int32_t end = last_t1 - (int32_t)(wait + 1u) + uvm2_curve_off;
        uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, (uint32_t)(end < 2 ? 2 : end > 255 ? 255 : end));
    }
    s_portb = 0x81u;
    curve_beam(0, UVM2_CURVE_BLANK);
    vx_t1cl_forget();
    uvm2_draw_invalidate();
    if (uvm2_curve_keep) {
        /* UNDER TEST (uvm2_curve_keep): no re-zero after the curve; the pen is taken to be at
         * its last point, so a curve that starts there goes on without a jump */
        int xq = curve_round(xi[n - 1] * 16.f), yq = curve_round(yi[n - 1] * 16.f);
        ROTATE(xq, yq);
#if UVM2_Q_BITS > 0
        int px_ = xq, py_ = yq;
#else
        int px_ = (xq + (xq < 0 ? -8 : 8)) / 16, py_ = (yq + (yq < 0 ? -8 : 8)) / 16;
#endif
        if (s_stage_on) px_ = stage_mul(px_, s_stage_wq) + s_stage_x, py_ = stage_mul(py_, s_stage_hq) + s_stage_y;
        s_pos_x = px_, s_pos_y = py_;
        uvm2_curve_ywrites_last = ywrites;
        return pieces;
    }
    uvm2_draw_reset();
    curve_beam(0, 0);
    s_rezero_owed = 1;
    uvm2_curve_ywrites_last = ywrites;
    return pieces;
}

/* THE DAC, ONE CODE AT A TIME: a jump to (x0, y0), Y's code into the sample-and-hold, then ONE
 * ramp of t1 cycles with X's code on the DAC, lit. What a scope sees move is what that code
 * gives -- the curves' models take the DAC as linear, and small codes looked to give more than
 * that (tramos: the octants where one axis is slow overshoot along it, 2026-12-17). A test's
 * tool, not a drawing primitive. */
void uvm2_draw_dac_probe(float x0, float y0, int xcode, int ycode, int t1)
{
    if (t1 < 2) t1 = 2;
    if (t1 > 255) t1 = 255;
    extend_stroke_t1ch();
    curve_beam(0, UVM2_CURVE_BLANK);
    uvm2_draw_penup();
    uvm2_draw_move_abs_q4(curve_round(x0 * 16.f), curve_round(y0 * 16.f));
    uvm2_emit_raw(UVM2_VIA_PORTA, curve_clip((float)ycode), 0);
    uvm2_emit_raw(UVM2_VIA_PORTB, 0x80u, uvm2_curve_settle ? uvm2_curve_settle : 2u);
    uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, 0);
    uvm2_emit_raw(UVM2_VIA_PORTA, curve_clip((float)xcode), 0);
    uvm2_emit_raw(UVM2_VIA_T1CL, (uint32_t)t1 & 0xFFu, 0);
    uvm2_emit_raw(UVM2_VIA_T1CH, 0, 1);
    curve_beam(1, (uint32_t)t1);
    uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, 20);
    s_portb = 0x81u;
    curve_beam(0, UVM2_CURVE_BLANK);
    vx_t1cl_forget();
    uvm2_draw_invalidate();
    uvm2_draw_reset();
    curve_beam(0, 0);
    s_rezero_owed = 1;
}

/* WHAT ONE Y WRITE COSTS X, ALONE: a jump to (x0, y0), Y's code into the hold, then ONE ramp of
 * `pieces` pieces of `piece_t` cycles each with X's code on the DAC -- written piece by piece
 * the way curve_draw_runs does, T1 restarted each time -- and in `nwrites` of them (spread
 * evenly) the SAME Y code written again in the middle of the ramp, by the same sequence runs
 * uses. The hold does not change, so the difference in X against nwrites = 0 is what the
 * writes cost: the window (Y's code on the DAC) and the sign bit's pulse when X's code is
 * negative and Y's is not (tramos, 2026-12-17). A test's tool, not a drawing primitive. */
void uvm2_draw_ywrite_probe(float x0, float y0, int xcode, int ycode, int pieces, int piece_t, int nwrites)
{
    if (pieces < 1) pieces = 1;
    if (pieces > 64) pieces = 64;
    if (piece_t < 8) piece_t = 8;
    if (piece_t > 200) piece_t = 200;
    if (nwrites < 0) nwrites = 0;
    if (nwrites > pieces) nwrites = pieces;
    const uint8_t xc = curve_clip((float)xcode), yc = curve_clip((float)ycode);
    extend_stroke_t1ch();
    curve_beam(0, UVM2_CURVE_BLANK);
    uvm2_draw_penup();
    uvm2_draw_move_abs_q4(curve_round(x0 * 16.f), curve_round(y0 * 16.f));
    uvm2_emit_raw(UVM2_VIA_PORTA, yc, 0);
    uvm2_emit_raw(UVM2_VIA_PORTB, 0x80u, uvm2_curve_settle ? uvm2_curve_settle : 2u);
    uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, 0);
    int done = 0;
    for (int k = 0; k < pieces; k++) {
        const int last = k == pieces - 1;
        /* piece k writes Y if the count of writes due by its end moved past the count so far */
        const int due = ((k + 1) * nwrites) / pieces;
        if (k > 0 && due > done) {
            uvm2_emit_raw(UVM2_VIA_PORTA, yc, uvm2_curve_wgap);
            uvm2_emit_raw(UVM2_VIA_PORTB, 0x80u, CURVE_MUX + uvm2_curve_wgap);
            uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, CURVE_MUXOFF + uvm2_curve_wgap);
            uvm2_emit_raw(UVM2_VIA_PORTA, xc, uvm2_curve_wgap);
            done++;
        } else {
            uvm2_emit_raw(UVM2_VIA_PORTA, xc, 0);
        }
        const uint32_t t1 = last ? (uint32_t)piece_t : 255u;
        uvm2_emit_raw(UVM2_VIA_T1CL, t1 & 0xFFu, 0);
        if (k == 0) {
            uvm2_emit_raw(UVM2_VIA_T1CH, 0, 1);
            curve_beam(1, (uint32_t)piece_t - 3u);
        } else {
            uvm2_emit_raw(UVM2_VIA_T1CH, 0, last ? (uint32_t)piece_t : (uint32_t)piece_t);
        }
    }
    uvm2_emit_raw(UVM2_VIA_PORTB, 0x81u, 20);
    s_portb = 0x81u;
    curve_beam(0, UVM2_CURVE_BLANK);
    vx_t1cl_forget();
    uvm2_draw_invalidate();
    uvm2_draw_reset();
    curve_beam(0, 0);
    s_rezero_owed = 1;
}

/* ONE SMOOTH PATH OF A VPy .vec IMAGE, drawn as one curve: intensity, y0, x0, flags (bit 0
 * smooth), 0, then 0xFF dy dx per segment and 0x02 at the end (vpy_codegen arm/drawing.rs).
 * The points are rebuilt from the deltas, offset by (ox, oy); the brightness is the caller's.
 * Here and not in each runtime because three serve it: the .um2's vpy_curve.c, the .um2's
 * svc (uvm2_svc.c) and the debug cartridge's BIOS (SYS_DRAW_VEC_CURVE), whose VPy games are
 * assembly only and link no C. Returns the pieces drawn; 0 if there was nothing to draw. */
int uvm2_draw_vec_path(const uint8_t *path, int ox, int oy)
{
    static float x[128], y[128];
    int n = 0;
    float px = (float)((int8_t)path[2] + ox), py = (float)((int8_t)path[1] + oy);
    x[n] = px, y[n] = py, n++;
    for (const uint8_t *c = path + 5; *c != 0x02 && n < 128; ) {
        if (*c == 0xFF) {
            py += (float)(int8_t)c[1], px += (float)(int8_t)c[2];
            x[n] = px, y[n] = py, n++;
            c += 3;
        } else {
            c++;
        }
    }
    return n >= 2 ? uvm2_draw_curve(x, y, n) : 0;
}

int uvm2_curve_resample(const float *x, const float *y, int n, float step,
                        float *ox, float *oy, int max)
{
    if (n <= 0 || max <= 0) return 0;
    int m = 0;
    ox[m] = x[0], oy[m] = y[0], m++;
    float carry = 0.f;                          /* distance walked since the last point out */
    for (int i = 1; i < n && m < max; i++) {
        const float dx = x[i] - x[i - 1], dy = y[i] - y[i - 1];
        const float d = __builtin_sqrtf(dx * dx + dy * dy);
        float t = step - carry;
        while (t <= d && m < max) {
            ox[m] = x[i - 1] + dx * t / d, oy[m] = y[i - 1] + dy * t / d, m++;
            t += step;
        }
        carry = d - (t - step);
    }
    if (m < max && carry > 0.25f * step) ox[m] = x[n - 1], oy[m] = y[n - 1], m++;
    return m;
}

/* BEZIER CURVES. Every curve is a cubic bezier: control points A C C A C C A ... (n = 3k + 1),
 * baked here to points about UVM2_BZ_STEP units apart, in float, and drawn as one curve
 * (uvm2_draw_curve). Why: a curve given as points (a .vec's whole-unit polyline, a shape's samples)
 * is a polygon to the drawing -- straight between its points, a corner at each; ENCAJE's wave came
 * out as "some curve and some lines" from its 21 points, and round from the same wave as 4 bezier
 * segments (2026-12-17). The same bake as VPy's .vec beziers (vecres.rs bezier_bake_fine), with
 * the steps by length instead of 16 a segment. */
volatile float uvm2_bz_step = 1.5f;        /* units between baked points */
#define UVM2_BZ_STEP (uvm2_bz_step > 0.25f ? uvm2_bz_step : 0.25f)
static float s_bzx[BENT_MAX], s_bzy[BENT_MAX];

int uvm2_draw_bezier(const float *x, const float *y, int n)
{
    if (n < 4) return n >= 2 ? uvm2_draw_curve(x, y, n) : 0;
    const int segs = (n - 1) / 3;
    /* each segment's steps by its control polygon's length; all of them within BENT_MAX */
    float total = 0.f;
    for (int g = 0; g < segs; g++)
        for (int k = 0; k < 3; k++) {
            const float dx = x[3 * g + k + 1] - x[3 * g + k], dy = y[3 * g + k + 1] - y[3 * g + k];
            total += __builtin_sqrtf(dx * dx + dy * dy);
        }
    float step = UVM2_BZ_STEP;
    if (total / step > (float)(BENT_MAX - 1 - segs)) step = total / (float)(BENT_MAX - 1 - segs);
    int m = 0;
    s_bzx[m] = x[0], s_bzy[m] = y[0], m++;
    for (int g = 0; g < segs; g++) {
        const float *X = x + 3 * g, *Y = y + 3 * g;
        float L = 0.f;
        for (int k = 0; k < 3; k++) {
            const float dx = X[k + 1] - X[k], dy = Y[k + 1] - Y[k];
            L += __builtin_sqrtf(dx * dx + dy * dy);
        }
        int st = (int)(L / step + 0.999f);
        if (st < 1) st = 1;
        for (int i = 1; i <= st && m < BENT_MAX; i++) {
            const float t = (float)i / (float)st, u = 1.f - t;
            const float w0 = u * u * u, w1 = 3.f * u * u * t, w2 = 3.f * u * t * t, w3 = t * t * t;
            s_bzx[m] = w0 * X[0] + w1 * X[1] + w2 * X[2] + w3 * X[3];
            s_bzy[m] = w0 * Y[0] + w1 * Y[1] + w2 * Y[2] + w3 * Y[3];
            m++;
        }
    }
    return uvm2_draw_curve(s_bzx, s_bzy, m);
}

/* THE BUILDER: a shape given as a function (a point for each t) becomes bezier segments whose
 * anchors are points of the function and whose controls come from its derivative there -- the
 * tangent of the shape itself, not one guessed from neighbouring points, so a corner between two
 * pieces stays a corner. uvm2_bz_line adds a straight segment. One uvm2_bz_draw draws it all as
 * one curve. */
#define UVM2_BZ_MAX 769                     /* control points: 256 segments */
static float s_bcx[UVM2_BZ_MAX], s_bcy[UVM2_BZ_MAX];
static int s_bcn;

void uvm2_bz_begin(void) { s_bcn = 0; }

void uvm2_bz_fn(void (*f)(void *ctx, float t, float *x, float *y), void *ctx, float t0, float t1, int nseg)
{
    if (nseg < 1) nseg = 1;
    const float dt = (t1 - t0) / (float)nseg, h = dt * 0.01f;
    float ax, ay;
    f(ctx, t0, &ax, &ay);
    if (s_bcn == 0) s_bcx[0] = ax, s_bcy[0] = ay, s_bcn = 1;
    for (int i = 0; i < nseg && s_bcn + 3 <= UVM2_BZ_MAX; i++) {
        const float ta = t0 + dt * (float)i, tb = ta + dt;
        float x0, y0, x1, y1, pxa, pya, mxa, mya, pxb, pyb, mxb, myb;
        f(ctx, ta, &x0, &y0);
        f(ctx, tb, &x1, &y1);
        f(ctx, ta + h, &pxa, &pya); f(ctx, ta - h, &mxa, &mya);
        f(ctx, tb + h, &pxb, &pyb); f(ctx, tb - h, &mxb, &myb);
        /* d/dt by central difference, times dt / 3: Hermite to bezier */
        const float k = dt / (3.f * 2.f * h);
        s_bcx[s_bcn] = x0 + (pxa - mxa) * k, s_bcy[s_bcn] = y0 + (pya - mya) * k;
        s_bcx[s_bcn + 1] = x1 - (pxb - mxb) * k, s_bcy[s_bcn + 1] = y1 - (pyb - myb) * k;
        s_bcx[s_bcn + 2] = x1, s_bcy[s_bcn + 2] = y1;
        s_bcn += 3;
    }
}

void uvm2_bz_line(float x, float y)
{
    if (s_bcn == 0) { s_bcx[0] = x, s_bcy[0] = y, s_bcn = 1; return; }
    if (s_bcn + 3 > UVM2_BZ_MAX) return;
    const float x0 = s_bcx[s_bcn - 1], y0 = s_bcy[s_bcn - 1];
    s_bcx[s_bcn] = x0 + (x - x0) / 3.f, s_bcy[s_bcn] = y0 + (y - y0) / 3.f;
    s_bcx[s_bcn + 1] = x0 + (x - x0) * 2.f / 3.f, s_bcy[s_bcn + 1] = y0 + (y - y0) * 2.f / 3.f;
    s_bcx[s_bcn + 2] = x, s_bcy[s_bcn + 2] = y;
    s_bcn += 3;
}

int uvm2_bz_draw(void)
{
    const int r = uvm2_draw_bezier(s_bcx, s_bcy, s_bcn);
    s_bcn = 0;
    return r;
}

/* A SPLINE THROUGH POINTS: for curves that are samples, not formulas -- a tentacle or a stalk
 * moved by physics. Each stretch between two points becomes a bezier segment whose tangents come
 * from the neighbours (Catmull-Rom, weighted by the stretches' lengths so an uneven spacing does
 * not overshoot), then uvm2_draw_bezier. A path whose last point is its first closes smoothly;
 * a point given twice is a CORNER (each side keeps its own tangent). */
int uvm2_draw_spline(const float *x, const float *y, int n)
{
    if (n < 3) return n == 2 ? uvm2_draw_curve(x, y, n) : 0;
    /* the points without the doubles, a corner flag on each kept one */
    static float px[257], py[257];
    static uint8_t corner[257];
    int m = 0;
    for (int i = 0; i < n && m < 257; i++) {
        if (m && __builtin_fabsf(x[i] - px[m - 1]) < 1e-4f && __builtin_fabsf(y[i] - py[m - 1]) < 1e-4f) {
            corner[m - 1] = 1;
            continue;
        }
        px[m] = x[i], py[m] = y[i], corner[m] = 0, m++;
    }
    if (m < 2) return 0;
    const int closed = m > 3 && __builtin_fabsf(px[0] - px[m - 1]) < 1e-3f && __builtin_fabsf(py[0] - py[m - 1]) < 1e-3f;
    if (closed && corner[m - 1]) corner[0] = 1;
    uvm2_bz_begin();
    uvm2_bz_line(px[0], py[0]);   /* the first anchor */
    for (int i = 0; i + 1 < m && s_bcn + 3 <= UVM2_BZ_MAX; i++) {
        const float dx = px[i + 1] - px[i], dy = py[i + 1] - py[i];
        const float d = __builtin_sqrtf(dx * dx + dy * dy);
        float c[2][2];
        for (int e = 0; e < 2; e++) {               /* e 0: leaving point i; 1: arriving at i+1 */
            const int j = i + e;
            int pv = j - 1, nx = j + 1;
            if (closed) { if (pv < 0) pv = m - 2; if (nx > m - 1) nx = 1; }
            float tx = dx / (d > 1e-6f ? d : 1.f), ty = dy / (d > 1e-6f ? d : 1.f);   /* default: along the chord */
            if (!corner[j] && pv >= 0 && nx <= m - 1) {
                const float ax = px[j] - px[pv], ay = py[j] - py[pv], bx = px[nx] - px[j], by = py[nx] - py[j];
                const float la = __builtin_sqrtf(ax * ax + ay * ay), lb = __builtin_sqrtf(bx * bx + by * by);
                if (la > 1e-6f && lb > 1e-6f) {
                    /* the direction: the two neighbouring stretches, each as a unit, averaged */
                    float ux = ax / la + bx / lb, uy = ay / la + by / lb;
                    const float ul = __builtin_sqrtf(ux * ux + uy * uy);
                    if (ul > 1e-6f) tx = ux / ul, ty = uy / ul;
                }
            }
            const float k = d / 3.f * (e ? -1.f : 1.f);
            c[e][0] = px[j] + tx * k, c[e][1] = py[j] + ty * k;
        }
        s_bcx[s_bcn] = c[0][0], s_bcy[s_bcn] = c[0][1];
        s_bcx[s_bcn + 1] = c[1][0], s_bcy[s_bcn + 1] = c[1][1];
        s_bcx[s_bcn + 2] = px[i + 1], s_bcy[s_bcn + 2] = py[i + 1];
        s_bcn += 3;
    }
    return uvm2_bz_draw();
}
