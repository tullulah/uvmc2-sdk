/*
 * uvm2_usbaudio.h — the game's sound out of USB headphones plugged into the cartridge.
 *
 * Both cartridges wire their USB-C the same way (hardware/uvm2/uvm2.jpeg; the debug cart's
 * J1 in its netlist): VBUS on the +5V rail, so the port is powered while the console is on,
 * and D+/D- on the RP2350's own USB PHY, which can be a HOST. Apple's USB-C EarPods power up
 * on it and enumerate at full speed as a USB Audio Class 2 device (hardware/uvm2/usbprobe).
 * On the debug cart, which has no DAC, this is the only audio out there is.
 *
 * It is a minimal host of its own, not TinyUSB: TinyUSB's RP2040 host does no isochronous
 * transfers, its interrupt handler panics on an endpoint it did not open, and it is ~18 KB a
 * big game has not got in SRAM. This one enumerates, picks the device's playback alternate
 * (16-bit stereo if it has one, else 24-bit), sets the sample rate, and streams one packet a
 * millisecond as isochronous transactions on the controller's EPX.
 *
 * IT SITS UNDER uvm2_jack, and nothing chooses it: the port is a host from the jack's first
 * sound on, and while headphones are plugged in and playing, whatever a game writes to the
 * jack (uvm2_jack_write/_lr, which the VPy jukebox calls) comes here instead of the DAC,
 * resampled from UVM2_JACK_RATE to the device's rate. Unplugged, the DAC takes over again. A
 * game does not call any of this; uvm2_jack does.
 *
 * Not with UVM2_USB_MONITOR (the debug monitor owns the same port, as a device).
 */
#ifndef UVM2_USBAUDIO_H
#define UVM2_USBAUDIO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The port as a host, waiting for a device. `ring` is the jack's DMA ring (`words`, a power of
 * two, at least 2048): with SOUND USB the DAC never starts, so the stream borrows its memory
 * instead of keeping 8 KB of its own in every game's SRAM. */
void uvm2_usbaudio_start(uint32_t *ring, uint32_t words);
void uvm2_usbaudio_poll(void);               /* once a frame: attach, enumerate, detach */
void uvm2_usbaudio_write_lr(const int16_t *l, const int16_t *r, int n);   /* UVM2_JACK_RATE */
int  uvm2_usbaudio_space(void);              /* samples to write now to stay ahead */
int  uvm2_usbaudio_queued(void);             /* written, not played yet */
int  uvm2_usbaudio_playing(void);            /* 1 while a device takes the sound */

/* THE VOLUME, which the headphones' own buttons move (their HID interface: volume up / down,
 * mute), applied here to the samples in 3 dB steps: 0 silent .. 16 full. It starts where it was
 * last left (the console's config, `usb_volume`; 12 the first time) and is saved there 2 s after
 * the buttons stop moving it; mute is not saved. Negative from _volume = muted (-1 - level). */
int      uvm2_usbaudio_volume(void);
void     uvm2_usbaudio_set_volume(int v);
/* the headphones' buttons held now: bit 0 volume up, 1 volume down, 2 play/pause, 3 mute */
uint32_t uvm2_usbaudio_buttons(void);

/* WHAT IT SEES, for a game or a test to put on the screen:
 *   0 off   1 waiting for a device   2 enumerating   3 playing   4 a device it cannot play to
 *   (not audio, no playback endpoint, a format it does not do)   5 a transfer failed */
int         uvm2_usbaudio_state(void);
const char *uvm2_usbaudio_report(void);      /* one line: state, ids, format, rate, packets */

#ifdef __cplusplus
}
#endif

#endif /* UVM2_USBAUDIO_H */
