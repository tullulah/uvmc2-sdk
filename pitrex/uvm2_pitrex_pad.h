/* uvm2_pitrex_pad.h — the controller port of a PiTrex's resident radio monitor.
 *
 * The monitor (see uvm2_pitrex_sound.h for what it is) keeps here, at a fixed address, the
 * state of the Bluetooth controller it has connected: what is held now, written whole on
 * every report the controller sends. `on` is 1 while one is connected; `n` moves with each
 * report. Sticks are -128..127, right and DOWN positive, as the controller gives them;
 * triggers 0..255. Nothing here is touched when there is no monitor.
 */
#ifndef UVM2_PITREX_PAD_H
#define UVM2_PITREX_PAD_H
#include <stdint.h>

#define UVM2_PITREX_PAD_ADDR  0x06009000u
#define UVM2_PITREX_PAD_MAGIC 0x50414431u       /* "PAD1" */

enum {  /* buttons, by where they are on the controller */
    UVM2_PAD_UP = 1 << 0, UVM2_PAD_DOWN = 1 << 1, UVM2_PAD_LEFT = 1 << 2, UVM2_PAD_RIGHT = 1 << 3,
    UVM2_PAD_SOUTH = 1 << 4, UVM2_PAD_EAST = 1 << 5, UVM2_PAD_WEST = 1 << 6, UVM2_PAD_NORTH = 1 << 7,     /* cross, circle, square, triangle */
    UVM2_PAD_L1 = 1 << 8, UVM2_PAD_R1 = 1 << 9, UVM2_PAD_L2 = 1 << 10, UVM2_PAD_R2 = 1 << 11,
    UVM2_PAD_SELECT = 1 << 12, UVM2_PAD_START = 1 << 13, UVM2_PAD_L3 = 1 << 14, UVM2_PAD_R3 = 1 << 15,
    UVM2_PAD_HOME = 1 << 16,
};

struct uvm2_pitrex_pad {
    volatile uint32_t magic;
    volatile uint32_t on;
    volatile uint32_t n;
    volatile uint32_t buttons;
    volatile int8_t   lx, ly, rx, ry;
    volatile uint8_t  l2, r2, spare[2];
};
#define UVM2_PITREX_PAD ((struct uvm2_pitrex_pad *)UVM2_PITREX_PAD_ADDR)
#endif
