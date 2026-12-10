/* uvm2_jack_pitrex.c — the SDK's line jack (uvm2_jack.h), on a board that has none.
 *
 * On the UVMC2 the arcade ports mix their sound — the recordings of the arcade's sound
 * circuits, the POKEYs — into 16-bit PCM for the cartridge's DAC. A PiTrex has no such output,
 * and until this file its answer was "no jack here": about forty ports had nowhere to send
 * their sound and were silent.
 *
 * THE CONSOLE'S OWN SPEAKER IS THE OUTPUT HERE. The same PCM goes to the SDK's sample player
 * as a stream (uvm2_smp.h), which plays it through the PSG's volume register with the writes
 * put into the draw list. It is four bits and the console's speaker, not sixteen and a line
 * output; it is also every one of those games sounding, with none of them changed.
 *
 * WHAT A GAME SEES is the jack's contract unchanged: init says 1, space says how many samples
 * to render now, write takes them at UVM2_JACK_RATE.
 *
 * A SWITCH, AND ITS HISTORY (PITREX_SPEAKER, on by default; 0 builds without it and the board
 * answers "no jack here" as before). The first night it was on (2026-11-24) the picture of
 * every game that opened the jack broke: letters with their strokes out of place, a square
 * with a notch in its side and its edges drawn as dots, while the same calibration screen in
 * the menu, which opens no jack, was clean. The cause was not the samples but the executor,
 * which took the cycles their commands ran long by out of the waits that followed — the ramp
 * finishing (uvm2_bus_pitrex.c). It gives every wait whole now.
 *
 * A BLUETOOTH SPEAKER OR HEADPHONES, WHEN THERE ARE ANY (uvm2_pitrex_sound.h). A PiTrex
 * whose menu has one connected says so at a fixed address, and then the same PCM goes
 * there, whole (sixteen bits), and the console's speaker is left quiet. Looked at on every
 * call, so a device that connects or goes away in the middle of a game is followed.
 */
#include <stdint.h>
#include "uvm2_jack.h"
#include "uvm2_smp.h"
#include "uvm2_pitrex_sound.h"

uint32_t uvm2_now_us(void);

/* HOW FAR AHEAD THE GAME RENDERS. The list a frame builds is replayed during the NEXT frame,
 * and the stream is read while the list is built: what is waiting has to cover the frame
 * being built, and one more against a frame that takes long. More than that is only delay
 * between what is on the screen and what is heard. */
#define JACK_AHEAD_FRAMES 2u
/* the slowest refresh a game is paced at here: the Cinematronics ports, at 38 (a frame of
 * theirs at 50 would have been cut a third short, which is a click every frame) */
#define JACK_FRAME_HZ     38u
#define JACK_AHEAD        (JACK_AHEAD_FRAMES * UVM2_JACK_RATE / JACK_FRAME_HZ)
#define JACK_CHUNK        64               /* stereo is folded to mono this many at a time */

static int s_on;

/* ── the Bluetooth device, through the monitor's ring ── */
/* HOW FAR AHEAD THE BLUETOOTH DEVICE IS WRITTEN: a tenth of a second, against the speaker's
 * two frames. A game's frame that comes late leaves the ring empty and a hole is heard (mgs:
 * one every six seconds with 52 ms ahead, console 2026-12-07); the device is already some
 * 150 ms behind the picture by its own nature, and the ring holds 8192 samples. */
#define BT_AHEAD    (UVM2_JACK_RATE / 10u)
#define BT_STALL_US 500000u              /* the monitor's beat not moving for this long: it is gone */
static uint32_t s_bt_beat, s_bt_beat_us;
static int bt_on(void)
{
    struct uvm2_pitrex_sound *p = UVM2_PITREX_SOUND;
    if (p->magic != UVM2_PITREX_SOUND_MAGIC || !p->on) { s_bt_beat_us = 0; return 0; }
    const uint32_t now = uvm2_now_us(), beat = p->beat;
    if (!s_bt_beat_us || beat != s_bt_beat) { s_bt_beat = beat; s_bt_beat_us = now | 1u; return 1; }
    return (uint32_t)(now - s_bt_beat_us) < BT_STALL_US;       /* (what a reset without a power-off leaves says `on` for ever) */
}
/* A Bluetooth device has two sides, so what goes to it always has: left, right, left... (a
 * game's one channel goes to both). The port counts entries; the jack counts samples. */
static uint32_t bt_fill(void) { return (UVM2_PITREX_SOUND->w - UVM2_PITREX_SOUND->r) / 2u; }
/* NEVER MORE THAN THE RING HOLDS: a write past the reader overwrites what it has still to
 * send, which it then sends early AND again in its place: the sound twice, a ring apart
 * (heard as an echo in mgs, console 2026-12-10). What does not fit is left out, counted. */
uint32_t uvm2_jack_bt_clipped;
static void bt_write(const int16_t *l, const int16_t *r, int n)
{
    struct uvm2_pitrex_sound *p = UVM2_PITREX_SOUND;
    uint32_t w = p->w;
    const uint32_t used = w - p->r, room = used >= UVM2_PITREX_SOUND_RING ? 0u : (UVM2_PITREX_SOUND_RING - used) / 2u;
    if ((uint32_t)n > room) { uvm2_jack_bt_clipped += (uint32_t)n - room; n = (int)room; }
    p->hz = UVM2_JACK_RATE;
    p->channels = 2;
    for (int i = 0; i < n; i++) {
        p->pcm[w++ & (UVM2_PITREX_SOUND_RING - 1u)] = l[i];
        p->pcm[w++ & (UVM2_PITREX_SOUND_RING - 1u)] = r[i];
    }
    p->w = w;
}

int uvm2_jack_init(void)
{
#ifdef UVM2_PITREX_SPEAKER
    if (!s_on) { uvm2_smp_stream_open(UVM2_JACK_RATE); s_on = 1; }
    return 1;
#else
    return 0;
#endif
}

int uvm2_jack_ok(void) { return s_on; }

int uvm2_jack_set(int on)
{
    if (on) return uvm2_jack_init();
    if (s_on) { uvm2_smp_stream_close(); s_on = 0; }
    return 0;
}

/* WHERE THE SOUND GOES IS DECIDED ONCE, WHEN THE ROOM IS ASKED FOR, and the writes that follow
 * go there. Asked twice, the Bluetooth device's state could answer differently between the two
 * (bt_on looks at the clock): the room of the speaker written into the device's ring, past its
 * end, or a tenth of a second meant for the device out of the speaker as well. Both heard as an
 * echo (mgs, console 2026-12-10). uvm2_jack_dest_flips counts the times they would have differed. */
static int s_dest_bt = -1;
uint32_t uvm2_jack_dest_flips;
static int dest_bt(void)
{
    if (s_dest_bt < 0) s_dest_bt = bt_on();
    return s_dest_bt;
}
int uvm2_jack_space(void)
{
    if (!s_on) return 0;
    const int bt = s_dest_bt = bt_on();
    const uint32_t fill = bt ? bt_fill() : uvm2_smp_stream_fill(), ahead = bt ? BT_AHEAD : JACK_AHEAD;
    return fill >= ahead ? 0 : (int)(ahead - fill);
}

int uvm2_jack_queued(void)
{
    return !s_on ? 0 : dest_bt() ? (int)bt_fill() : (int)uvm2_smp_stream_fill();
}

void uvm2_jack_write(const int16_t *s, int n)
{
    if (!s_on) return;
    if (dest_bt() != bt_on()) uvm2_jack_dest_flips++;
    if (dest_bt()) bt_write(s, s, n);
    else uvm2_smp_stream_write(s, n);
}

/* One speaker: the two channels' mean. A Bluetooth device gets both. */
void uvm2_jack_write_lr(const int16_t *l, const int16_t *r, int n)
{
    int16_t mono[JACK_CHUNK];
    if (s_on && dest_bt()) { if (!bt_on()) uvm2_jack_dest_flips++; bt_write(l, r, n); return; }
    while (s_on && n > 0) {
        const int take = n < JACK_CHUNK ? n : JACK_CHUNK;
        for (int i = 0; i < take; i++) mono[i] = (int16_t)(((int32_t)l[i] + r[i]) / 2);
        uvm2_jack_write(mono, take);
        l += take; r += take; n -= take;
    }
}

/* What the cartridge's driver reports about its PIO, DMA and clock: there are none here. */
int      uvm2_jack_dma(void)     { return -1; }
int      uvm2_jack_sm(void)      { return -1; }
uint32_t uvm2_jack_clk(void)     { return 0; }
uint32_t uvm2_jack_div_q8(void)  { return 0; }
uint32_t uvm2_jack_pinctrl(void) { return 0; }
uint32_t uvm2_jack_base(void)    { return 0; }
/* The debug cart's USB headphones (UVM2_USB_JACK): not this board's. */
int      uvm2_jack_usb_playing(void) { return 0; }
int      uvm2_jack_usb_wait(void)    { return 0; }
