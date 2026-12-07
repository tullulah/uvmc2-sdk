/* uvm2_pitrex_sound.h — the sound port of a PiTrex's resident radio monitor.
 *
 * A PiTrex whose menu runs the radio (WiFi, Bluetooth) keeps that in a program of its own
 * on another core, in memory no game is loaded over. When it has a Bluetooth audio device
 * connected, it takes 16-bit PCM from this ring, at a fixed address, and plays it there.
 *
 *   the game (core 0)   writes samples and moves `w`; says their rate in `hz` and whether
 *                       they are one channel or two in `channels`
 *   the monitor         sets `magic` and `on`, plays in real time and moves `r`
 *
 * One writer per field. The jack's driver for this board (uvm2_jack_pitrex.c) sends a
 * game's sound here instead of to the console's speaker while `on` is 1; a game sees only
 * uvm2_jack.h. With no monitor, or no audio device, nothing at this address is touched.
 */
#ifndef UVM2_PITREX_SOUND_H
#define UVM2_PITREX_SOUND_H
#include <stdint.h>

#define UVM2_PITREX_SOUND_ADDR  0x0600A000u
#define UVM2_PITREX_SOUND_MAGIC 0x534E4431u     /* "SND1" */
#define UVM2_PITREX_SOUND_RING  8192u           /* samples; a power of two */

struct uvm2_pitrex_sound {
    volatile uint32_t magic;
    volatile uint32_t on;           /* 1 while a device is taking sound */
    volatile uint32_t beat;         /* moves while the monitor is playing or waiting to: it is alive */
    volatile uint32_t r;            /* the reader's place */
    volatile uint32_t w;            /* the writer's */
    volatile uint32_t hz;           /* the rate of what is written */
    volatile uint32_t channels;     /* 2: left, right, left... in `pcm` (and `r`, `w` still count its entries); 0 or 1: one channel */
    uint32_t spare[1];
    int16_t  pcm[UVM2_PITREX_SOUND_RING];
};
#define UVM2_PITREX_SOUND ((struct uvm2_pitrex_sound *)UVM2_PITREX_SOUND_ADDR)
#endif
