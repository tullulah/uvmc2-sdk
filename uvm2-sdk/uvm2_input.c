/*
 * uvm2_input.c — buttons and joysticks over the halted bus.
 *
 * Input cannot be recorded into the command stream: it needs the data bus
 * turned around mid-cycle, so these run as direct accesses.  They must run
 * BETWEEN frames, while /ZERO holds the beam clamped at centre — the sequences
 * below drive Port B for the PSG and the mux, which disturbs the ramp state.
 * So they run right after replaying a frame.
 *
 * The byte sequences are kept exactly as they were proven on hardware.
 * Deliberately literal: the Vectrex documentation
 * disagrees with itself about the polarity of Port B bit 0 (the VIA register
 * map calls 0 "enable mux", the BIOS Joy_Digital listing treats 1 as enable),
 * and these sequences are the version that demonstrably works.  Do not
 * "clean these up" without a Vectrex in front of you.
 */

#include "uvm2_bus.h"
#include "uvm2_input.h"

/* Port B control bytes for the AY-3-8910 handshake (BC1 = bit 3, BDIR = bit 4).
 *
 * BIT 7 GOES INSIDE THE CONSTANT, not at the point of use. PB7 is /RAMP, and these bytes
 * go out on Port B while Port A -- which IS the beam's DAC -- carries first the register
 * number and then the value. With bit 7 at zero the integrators run free with that garbage
 * on the DAC: a bright segment from the origin in an arbitrary direction, on EVERY PSG
 * access. And there is one per sound frame and another per controller read.
 *
 * The axis readers already protected themselves by writing UVM2_PB_RAMP_OFF | ... on every
 * line; uvm2_psg_write, uvm2_psg_read and uvm2_read_buttons were left out. Putting it in
 * the definition means no call site can forget it.
 *
 * The PSG does not notice: it only looks at BC1 (bit 3) and BDIR (bit 4). Bit 0 = 1 in all
 * three also leaves the analog mux disabled, which is what they already did.
 *
 * That this window was the culprit was already MEASURED, in this same file below: "with the
 * input read removed entirely the stray bright vectors dropped from 4-5 to 1" (hardware,
 * 2026-08-04). */
#define PSG_LATCH_ADDR  (UVM2_PB_RAMP_OFF | 0x19u)  /* BDIR | BC1 → latch reg nº */
#define PSG_READ        (UVM2_PB_RAMP_OFF | 0x09u)  /* BC1  → reg on the bus     */
#define PSG_INACTIVE    (UVM2_PB_RAMP_OFF | 0x01u)
#define PSG_WRITE       (UVM2_PB_RAMP_OFF | 0x11u)  /* BDIR → write to the PSG   */

/* PSG register 14 carries both joystick button ports: bits 0-3 = J1,
 * bits 4-7 = J2, active low. */
#define PSG_REG_BUTTONS 0x0Eu

static int s_analog = 0;

/* PORT B's DIRECTION, CHECKED BEFORE TALKING TO THE PSG. BC1 and BDIR are PB3/PB4: with DDRB
 * not 0x9F they are inputs, the PSG is never selected and every read is the floating bus,
 * 0xFF -- "nothing pressed". Measured on MGS (2026-11-09): DDRB read back 0x81, which is
 * UVM2_PB_IDLE, PORT B's own value: a write to ORB had landed in DDRB (RS1 the only address
 * bit between them) during the list, and the buttons read 0xFF until the next list's
 * via_setup. Put back here unless it is 0, which is reset_poll's sign of a VIA in reset and
 * must stay so. uvm2_ddrb_fixes counts the times: each is a write the bus misplaced. */
volatile uint32_t uvm2_ddrb_fixes;
/* DIAGNOSTIC: DDRB read twice in a row -- the first read of a window after the stream, and
 * again. "first wrong, second 0x9F" accuses the read, "both wrong" the register itself. */
volatile uint32_t uvm2_ddrb_first_only, uvm2_ddrb_both;
static void psg_ddrb(void)
{
    const uint8_t d0 = uvm2_via_read(UVM2_VIA_DDRB);
    const uint8_t d = uvm2_via_read(UVM2_VIA_DDRB);
    if (d0 != 0x9Fu && d0 != 0x00u) { if (d == 0x9Fu) uvm2_ddrb_first_only++; else uvm2_ddrb_both++; }
    if (d != 0x00u && d != 0x9Fu) {
        uvm2_via_write(UVM2_VIA_DDRB, 0x9F);
        uvm2_ddrb_fixes++;
    }
}

void uvm2_input_set_analog(int enable) { s_analog = enable; }

static int s_two_sticks = 0;
void uvm2_input_set_two_sticks(int enable) { s_two_sticks = enable; }

#ifdef UVM2_PITREX
/* THE BUTTONS, ASKED TWICE WHEN THEY CHANGE (the PiTrex). MGS, 2026-12-07, pad untouched: with
 * every port read already confirmed (uvm2_bus_pitrex.c), one blank's buttons still came back
 * 0x0E -- the PSG's register number, which this very sequence had just put on port A. Two
 * reads agreed on it, so the byte was really there: one of the sequence's WRITES did not do
 * its work (port A left an output, or the PSG never asked to drive), and which one is not
 * known. A changed byte is therefore asked for again with the whole sequence, and a third
 * time if the two differ; a real press is still there the second time.
 * uvm2_btn_rereads counts the second sequences, uvm2_btn_refuted the changes they denied. */
volatile uint32_t uvm2_btn_check = 1, uvm2_btn_rereads, uvm2_btn_refuted, uvm2_btn_refuted_last;
static uint8_t read_buttons_once(void);

/* A BLUETOOTH CONTROLLER, WHEN THE MENU'S MONITOR HAS ONE CONNECTED (uvm2_pitrex_pad.h): it
 * plays beside the console's own, as stick 1. Its buttons press the console's four —
 * square, triangle, cross, circle are 1, 2, 3, 4, and so are L1, L2, R2, R1 — and its left
 * stick or its d-pad, whichever is away from the centre, is the stick. A game that wants
 * all of the controller reads the port itself, and sets uvm2_pad_as_console to 0 so that
 * nothing of it is pressed twice. */
#include "uvm2_pitrex_pad.h"
volatile int uvm2_pad_as_console = 1;
enum { PAD_DEADZONE = 24 };             /* of 127: a resting stick of these controllers sits within a few counts of 0 */
static int pad_there(void)
{
    const struct uvm2_pitrex_pad *p = UVM2_PITREX_PAD;
    return uvm2_pad_as_console && p->magic == UVM2_PITREX_PAD_MAGIC && p->on == 1;
}
static uint8_t pad_buttons(void)        /* active low, as the console's: a 0 where one is held */
{
    uint8_t v = 0xFF;
    if (pad_there()) {
        const uint32_t b = UVM2_PITREX_PAD->buttons;
        if (b & (UVM2_PAD_WEST | UVM2_PAD_L1)) v &= (uint8_t)~1u;
        if (b & (UVM2_PAD_NORTH | UVM2_PAD_L2)) v &= (uint8_t)~2u;
        if (b & (UVM2_PAD_SOUTH | UVM2_PAD_R2)) v &= (uint8_t)~4u;
        if (b & (UVM2_PAD_EAST | UVM2_PAD_R1)) v &= (uint8_t)~8u;
    }
    return v;
}
/* 1 and the stick it holds (the console's sense: right and UP positive), or 0 when it is at rest */
static int pad_stick(int *x, int *y)
{
    if (!pad_there()) return 0;
    const struct uvm2_pitrex_pad *p = UVM2_PITREX_PAD;
    const uint32_t b = p->buttons;
    int px = p->lx, py = -(int)p->ly;
    if (b & UVM2_PAD_LEFT) px = -127;
    if (b & UVM2_PAD_RIGHT) px = 127;
    if (b & UVM2_PAD_UP) py = 127;
    if (b & UVM2_PAD_DOWN) py = -127;
    if (px > -PAD_DEADZONE && px < PAD_DEADZONE && py > -PAD_DEADZONE && py < PAD_DEADZONE) return 0;
    *x = px > 127 ? 127 : px; *y = py > 127 ? 127 : py;
    return 1;
}

uint8_t uvm2_read_buttons(void)
{
    static uint8_t s_last = 0xFF;
    uint8_t v = read_buttons_once();
    if (uvm2_btn_check && v != s_last) {
        const uint8_t w = read_buttons_once();
        uvm2_btn_rereads++;
        if (w != v) {
            const uint8_t x = read_buttons_once();
            uvm2_btn_refuted++;
            uvm2_btn_refuted_last = (uint32_t)v << 16 | (uint32_t)w << 8 | x;
            v = x == v ? v : w;
        }
    }
    s_last = v;
    return v & pad_buttons();
}
static uint8_t read_buttons_once(void)
#else
uint8_t uvm2_read_buttons(void)
#endif
{
    uint8_t raw;

    /* TO WRITE THE REGISTER NUMBER, PORT A HAS TO BE AN OUTPUT.
     *
     * This used to be taken for granted — "whoever ran before will have left it like that"
     * — which is an assumption about ordering, not a guarantee. If the port is still an
     * input, the 0x0E never reaches the bus, the PSG does NOT latch register 14 and keeps
     * the last one it was given; reading it returns THAT. It fits what was measured under
     * dual core: a constant 0x3F, which is exactly the contents of register 7, the mixer
     * the audio writes.
     *
     * On a single core it worked by accident of ordering. A read cannot depend on who ran
     * before it. */
    psg_ddrb();
    uvm2_via_write(UVM2_VIA_DDRA, 0xFF);

    uvm2_via_write(UVM2_VIA_PORTA, PSG_REG_BUTTONS);
    uvm2_via_write(UVM2_VIA_PORTB, PSG_LATCH_ADDR);
    uvm2_via_write(UVM2_VIA_PORTB, PSG_INACTIVE);

    uvm2_via_write(UVM2_VIA_DDRA,  0x00);           /* Port A → input */
    uvm2_via_write(UVM2_VIA_PORTB, PSG_READ);
    raw = uvm2_via_read(UVM2_VIA_PORTA);
    uvm2_via_write(UVM2_VIA_PORTB, PSG_INACTIVE);
    uvm2_via_write(UVM2_VIA_DDRA,  0xFF);           /* Port A → output (the DAC) */

    /* Leave Port B where the drawing code expects it. */
    uvm2_via_write(UVM2_VIA_PORTB, UVM2_PB_IDLE);

    /* Returned RAW, exactly as the chip presents it: active-low, J1 in bits
     * 0-3 and J2 in bits 4-7.  The two button syscalls want different shapes
     * of this (see uvm2_svc.c), so inverting here would only mean undoing it. */
    return raw;
}

/* One axis, successive approximation — the BIOS Joy_Analog algorithm: walk the
 * DAC bit by bit, keeping each bit the comparator agrees with.  Costs about
 * seven extra read cycles per axis over the digital path.
 *
 * VALIDATED on the console 2026-10-02 (a debug cartridge, values read over SWD): right
 * +127, left -128, up +127, down -128; at rest X 4..12 and Y 31..48, not 0. It is now the
 * only axis read — see uvm2_read_axes for why the digital one went. */
static int read_axis_analog(int channel)
{
    const uint32_t sel     = (uint32_t)(channel << 1);
    const uint32_t inhibit = UVM2_PB_RAMP_OFF | 0x01u | sel;  /* PB0=1 -> mux OFF */
    const uint32_t enable  = UVM2_PB_RAMP_OFF | 0x00u | sel;  /* PB0=0 -> mux ON  */
    uint8_t pa = 0x00;      /* the D/A value, and the answer */
    uint8_t b  = 0x80;      /* bit under test — STARTS AT THE SIGN BIT */

    uvm2_via_write(UVM2_VIA_DDRA, 0xFF);   /* the DAC goes out on port A */

    /* Select while inhibited, enable to let the pot charge C307, then inhibit
     * again and convert off the held charge. That order is the BIOS's and it
     * matters: converting with the mux connected re-charges the cap from the
     * pot mid-conversion. */
    uvm2_via_write(UVM2_VIA_PORTB, inhibit);
    uvm2_via_write(UVM2_VIA_PORTA, 0x00);
    uvm2_via_write(UVM2_VIA_PORTB, enable);
    uvm2_bus_delay(32u * 5u);
    uvm2_via_write(UVM2_VIA_PORTB, inhibit);

    /* Successive approximation, transcribed from the cart's joy_analog (which is
     * itself Joy_Analog at $F1F5). The previous version here started at 0x40 and
     * never touched bit 7, so it could only ever return 0..0x7F: a centred stick
     * read ~64, every game saw "hard right", and Asteroids would only rotate one
     * way. The sign bit is the FIRST thing the comparator decides. */
    for (;;) {
        uvm2_bus_delay(10u);
        if ((uvm2_via_read(UVM2_VIA_PORTB) & 0x20u) == 0) {
            pa ^= b;                                  /* this bit overshot */
            uvm2_via_write(UVM2_VIA_PORTA, pa);
        }
        b >>= 1;
        if (b == 0) break;
        pa |= b;
        uvm2_via_write(UVM2_VIA_PORTA, pa);
    }

    uvm2_via_write(UVM2_VIA_PORTB, PSG_INACTIVE);
    return (int8_t)pa;
}

/* THE AXES COME FROM THE ANALOG READ ALONE, and the digital answer is made from it.
 *
 * The digital read probed the comparator with the DAC at +64 or -64, whichever way the stick
 * leant, and that probe left a DOT on the tube: with the brightness up, a spot on the
 * diagonal that followed the stick (south-west at rest or up, north-east down) in every game
 * and in the BIOS menu, and Minestorm had none. Bisected on the console 2026-10-02 over SWD:
 * the dot went with the axis read switched off, went with the read kept but the probe
 * dropped, and did not come back with the analog read — the BIOS's own Joy_Analog. Zeroing
 * the DAC after the probe did NOT cure it, so it is the probe itself, not what it leaves.
 *
 * THE REST IS NOT ZERO. Measured on the same console: X 4..12, Y 31..48. The first reading
 * is taken as the stick's centre — unless it is past REST_MAX, which is a stick already
 * pushed at power-on, and then 0 is the centre — and every reading is taken from it, each
 * side of it scaled to the full range (centre_axis).
 *   digital (the default): -127 / 0 / +127, past DIGITAL_AT either way, as before — and a
 *            rest of 40 in Y no longer reads as "up" to `if (J1_Y() > 32)`
 *   analog (uvm2_input_set_analog(1)): the centred value, 0 inside DEADZONE — the rest
 *            wanders by ~8 either side, measured */
#define REST_MAX    64   /* half the travel: further out at power-on is a pushed stick */
#define DIGITAL_AT  64   /* the old digital read's own threshold: its probe sat at +-64 */
#define DEADZONE    16   /* twice the rest's measured wander (~8) */
static int     s_centred;
static int     s_cx, s_cy;
static int clamp8(int v) { return v > 127 ? 127 : (v < -128 ? -128 : v); }

/* EACH HALF OF THE TRAVEL SCALED ON ITS OWN. Taking the rest off and nothing more left
 * the travel short on the side the rest leans to: with Y resting at ~40, up topped out at
 * 127 - 40 = 87 and down at -168 (clamped to -128), so up was a stick at two thirds in
 * every analog game — "up is slower than the other ways", on the console 2026-10-05 —
 * and a digital "up" needed more of a push. From the rest to either end is now the full
 * range: 0..127 up the one side, 0..-128 down the other. */
static int centre_axis(int raw, int rest)
{
    const int v = raw - rest;
    if (v >= 0) return rest < 127 ? v * 127 / (127 - rest) : 0;
    return rest > -128 ? v * 128 / (128 + rest) : 0;
}
static int shape(int v)
{
    if (!s_analog) return v > DIGITAL_AT ? 127 : (v < -DIGITAL_AT ? -127 : 0);
    if (v > -DEADZONE && v < DEADZONE) return 0;
    return clamp8(v);
}

#ifdef UVM2_PITREX
/* AN AXIS THAT JUMPS FOR ONE READ. MGS on a PiTrex, 2026-12-07, pad untouched: "up" or
 * "right" for a single blank, three times in 40 seconds, and the title's attract cut short.
 * The port reads themselves are confirmed there (uvm2_bus_pitrex.c, uvm2_via_read) and the
 * jumps went on, so it is not a byte misread: one of the comparator's seven answers comes
 * out wrong, and why is NOT known (the settling between the DAC's write and the read, when
 * the write lands a cycle late, is the suspect).
 *
 * So a reading that moved more than the stick's own noise at rest since the last one is
 * taken again, and a third time if those two disagree: the middle one of the three stands.
 * A stick really pushed costs one extra read per axis while it moves. AXIS_NOISE is the
 * widest rest span measured (Y, 31..48 on a debug cartridge, 2026-10-02: 17), no more.
 * uvm2_axis_rereads counts the second reads, uvm2_axis_jumps the ones the second refuted. */
#define AXIS_NOISE 17
volatile uint32_t uvm2_axis_check = 1, uvm2_axis_rereads, uvm2_axis_jumps, uvm2_axis_jump_last;   /* last: channel, the three raw readings */
static int axis_far(int a, int b) { return a - b > AXIS_NOISE || b - a > AXIS_NOISE; }
static int read_axis_checked(int channel)
{
    static int s_last[4];
    int v = read_axis_analog(channel);
    if (uvm2_axis_check && axis_far(v, s_last[channel])) {
        const int w = read_axis_analog(channel);
        uvm2_axis_rereads++;
        if (axis_far(v, w)) {
            const int x = read_axis_analog(channel);
            uvm2_axis_jumps++;
            uvm2_axis_jump_last = (uint32_t)channel << 24 | (uint32_t)(uint8_t)v << 16 | (uint32_t)(uint8_t)w << 8 | (uint8_t)x;
            /* the middle of v, w, x */
            v = (v < w) ? (w < x ? w : (v < x ? x : v)) : (v < x ? v : (w < x ? x : w));
        }
    }
    s_last[channel] = v;
    return v;
}
#define read_axis_analog read_axis_checked
#endif

uint32_t uvm2_read_axes(void)
{
    int jx = read_axis_analog(0);
    int jy = read_axis_analog(1);
    int j2x = 0, j2y = 0;

    if (!s_centred) {
        s_cx = (jx > -REST_MAX && jx < REST_MAX) ? jx : 0;
        s_cy = (jy > -REST_MAX && jy < REST_MAX) ? jy : 0;
        s_centred = 1;
    }
    jx = shape(clamp8(centre_axis(jx, s_cx)));
    jy = shape(clamp8(centre_axis(jy, s_cy)));

    /* STICK 2: channels 2 and 3 of the same mux, its own rest taken the first time it is read
     * (it may be asked for long after stick 1). Missing until 2026-11-29: an emulated Vectrex
     * on the PiTrex had nothing to give its games for stick 2. */
    if (s_two_sticks) {
        static int s_centred2, s_c2x, s_c2y;
        j2x = read_axis_analog(2);
        j2y = read_axis_analog(3);
        if (!s_centred2) {
            s_c2x = (j2x > -REST_MAX && j2x < REST_MAX) ? j2x : 0;
            s_c2y = (j2y > -REST_MAX && j2y < REST_MAX) ? j2y : 0;
            s_centred2 = 1;
        }
        j2x = shape(clamp8(centre_axis(j2x, s_c2x)));
        j2y = shape(clamp8(centre_axis(j2y, s_c2y)));
    }

    uvm2_via_write(UVM2_VIA_PORTB, UVM2_PB_IDLE);
#ifdef UVM2_PITREX
    {   /* the Bluetooth controller's stick, when it is held away from its centre */
        int px, py;
        if (pad_stick(&px, &py)) { jx = shape(px); jy = shape(py); }
    }
#endif

    return ((uint32_t)(uint8_t)(int8_t)jx  << 24)
         | ((uint32_t)(uint8_t)(int8_t)jy  << 16)
         | ((uint32_t)(uint8_t)(int8_t)j2x <<  8)
         |  (uint32_t)(uint8_t)(int8_t)j2y;
}

/* PSG register write, through the VIA's AY handshake. */
void uvm2_psg_write(uint32_t reg, uint32_t value)
{
    /* PORT A HAS TO BE AN OUTPUT: both the register number AND the value go out on it. If
     * it is not, neither arrives, and the symptom is bewildering — the sequencer fires at
     * the right instant, so the timing matches the real music, but the wrong registers and
     * values are heard. Observed on the console under dual core, 2026-08-12.
     *
     * It is the SAME bug uvm2_read_buttons and uvm2_psg_read had, and they were fixed
     * without looking at this one. All three took the port direction for granted, i.e. bet
     * that whoever ran before left it right. */
    uvm2_via_write(UVM2_VIA_DDRA, 0xFF);
    uvm2_via_write(UVM2_VIA_PORTA, reg & 0x0Fu);
    uvm2_via_write(UVM2_VIA_PORTB, PSG_LATCH_ADDR);
    uvm2_via_write(UVM2_VIA_PORTB, PSG_INACTIVE);

    uvm2_via_write(UVM2_VIA_PORTA, value & 0xFFu);
    uvm2_via_write(UVM2_VIA_PORTB, PSG_WRITE);
    uvm2_via_write(UVM2_VIA_PORTB, PSG_INACTIVE);
    uvm2_via_write(UVM2_VIA_PORTB, UVM2_PB_IDLE);
}

uint8_t uvm2_psg_read(uint32_t reg)
{
    uint8_t v;

    /* Same as uvm2_read_buttons: to put the register number on the bus, port A has to be
     * an OUTPUT. Taking it for granted is betting that whoever ran before left it so. */
    psg_ddrb();
    uvm2_via_write(UVM2_VIA_DDRA, 0xFF);
    uvm2_via_write(UVM2_VIA_PORTA, reg & 0x0Fu);
    uvm2_via_write(UVM2_VIA_PORTB, PSG_LATCH_ADDR);
    uvm2_via_write(UVM2_VIA_PORTB, PSG_INACTIVE);

    uvm2_via_write(UVM2_VIA_DDRA,  0x00);
    uvm2_via_write(UVM2_VIA_PORTB, PSG_READ);
    v = uvm2_via_read(UVM2_VIA_PORTA);
    uvm2_via_write(UVM2_VIA_PORTB, PSG_INACTIVE);
    uvm2_via_write(UVM2_VIA_DDRA,  0xFF);
    uvm2_via_write(UVM2_VIA_PORTB, UVM2_PB_IDLE);
    return v;
}
