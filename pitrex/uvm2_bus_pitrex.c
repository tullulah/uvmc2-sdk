/* uvm2_bus_pitrex.c — the bus layer of uvm2_bus.h, on a PiTrex (Raspberry Pi Zero 2 W).
 *
 * THE SAME LIST, ANOTHER WAY TO PUT IT ON THE BUS. uvm2_draw.c and the beam model
 * (vectrex-draw) are the ones every cartridge runs; this file is the only part that knows
 * the board. It replaces uvm2_bus.c, nothing else.
 *
 * WHAT IS DIFFERENT ABOUT THIS BOARD. The RP2350 cartridges drive the 6809 bus themselves
 * and have to find E's phase. The PiTrex does not: the Pi sets address and data, raises
 * LATCH_EN, and the board's own logic performs the access on a cycle of E and answers on
 * RDY (pitrexio-gpio.c, vectrexwrite). So every write is ALREADY synchronised to E by
 * hardware, and what is left to software is choosing WHICH cycle: a request raised before
 * the board's latch point takes the coming cycle, one raised after it takes the next.
 *
 * That latch point is a property of the board and it is MEASURED at start-up
 * (measure_latch_point), not written down: the executor then places each delayed request
 * half a period away from it, the furthest it can be from landing on the wrong cycle.
 *
 * TIME is the ARM cycle counter (PMCCNTR, enabled by the baremetal start-up), turned into
 * bus cycles by uvm2_cycles_per_e_q8, which is measured against the VIA's own timer 2.
 */
#include "uvm2_pitrex_cpu.h"
#include <stdint.h>
#include "uvm2_bus.h"
#include "uvm2_pitrex.h"
#include "baremetal/pitrexio-gpio.h"

uvm2_stats_t uvm2_stats;
uint32_t     uvm2_single_cycles;
uint32_t     uvm2_cycles_per_e_q8;

/* What start-up found, kept for whoever reports it (uvm2_pitrex_main.c writes them to the
 * card): there is no debug probe on this board. */
uvm2_pitrex_bus_t uvm2_pitrex_bus;

/* The VIA sits at $D000 on the Vectrex's bus; a list command carries only the register. */
#define VIA_BASE            0xD000u

/* The free-running system timer counts microseconds in CLO. */
#define BCM_PERI_BASE       UVM2_PITREX_PERI_BASE
#define BCM_ST_CLO          (*(volatile uint32_t *)(BCM_PERI_BASE + 0x3004u))

/* IFR bit 5: timer 2 has run out. */
#define VIA_IFR_T2          0x20u

/* ── Time ─────────────────────────────────────────────────────────────────── */

static inline uint32_t ccnt(void) { return pitrex_ccnt(); }   /* uvm2_pitrex_cpu.h */

uint32_t uvm2_now_us(void) { return BCM_ST_CLO; }

/* CPU cycles in `cycles` bus cycles. 64 bits because the longest delay of a command (4095)
 * times a period in Q8 (~170000) does not fit in 32. */
static inline uint32_t cpu_cycles(uint32_t cycles)
{
    return (uint32_t)(((uint64_t)cycles * uvm2_cycles_per_e_q8) >> 8);
}

static inline void spin_until(uint32_t from, uint32_t span)
{
    while ((uint32_t)(ccnt() - from) < span) { }
}

/* Interrupts off while the bus is being timed: an exception between two writes is a write
 * on the wrong cycle. Returns the CPSR to give back. */
static inline uint32_t irq_off(void)
{
    uint32_t cpsr;
    __asm__ volatile("mrs %0, cpsr" : "=r"(cpsr));
    __asm__ volatile("cpsid if");
    return cpsr;
}
static inline void irq_restore(uint32_t cpsr)
{
    __asm__ volatile("msr cpsr_c, %0" : : "r"(cpsr));
}

/* ── Start-up ─────────────────────────────────────────────────────────────── */

void uvm2_cpu_init(void) { }          /* .bss and the clock are the baremetal start-up's */
void uvm2_set_sys_clock(void) { }
void uvm2_bus_pads(void) { }          /* vectrexinit sets the GPIO, in uvm2_bus_halt */

#define VIA_IER_SET 0x80u      /* writing IER with bit 7 set SETS the other bits given */

/* The 6809 is halted by a jumper on the PiTrex, not by us: vectrexinit only CHECKS it, and
 * that check is the one thing that tells a missing jumper from a broken drawing. */
void uvm2_bus_halt(void)
{
    uvm2_pitrex_bus.init_result = vectrexinit(1);
    /* THE RESET BUTTON'S MARK (uvm2_pitrex.h, UVM2_PITREX_RESET_MARK): one bit of the VIA's
     * interrupt-enable register, set here and never written again. The console's reset
     * clears the whole VIA, so the bit gone IS the button — however short the press, and
     * whatever a list has put back since in the registers it does program. (DDRB, which the
     * cartridges watch, is written by every frame's list here: a quick press was over before
     * anyone looked, and the picture stayed black with the VIA's modes gone.) The bit enables
     * an interrupt on CB1, a line the cartridge port leaves unused; the 6809 is halted. */
    if (uvm2_pitrex_bus.init_result > 0)
        vectrexwrite(VIA_BASE | UVM2_VIA_IER, VIA_IER_SET | UVM2_PITREX_RESET_MARK);
}

/* THE PERIOD OF E IN CPU CYCLES, against the VIA's timer 2, which counts E and nothing
 * else. One-shot from T2_COUNT; IFR is polled until it runs out. The poll costs about one
 * bus cycle, so the error is a couple of cycles in T2_COUNT.
 *
 * BOUNDED. A VIA that never raises the flag would hang here, before anything is on screen
 * and with nothing on the card to say why. After T2_TIMEOUT_US the nominal period is used
 * and e_measured = 0 goes into the report. */
#define T2_COUNT            50000u    /* 33 ms: long enough for 0.01 %, short enough to boot */
/* Four times its length. In 64 bits: T2_COUNT * 1000000 alone does not fit in 32, and
 * the first kernel timed out after 1.6 ms because of it. */
#define T2_TIMEOUT_US       ((uint32_t)(4ull * T2_COUNT * 1000000ull / UVM2_BUS_HZ))
/* The ARM clock the baremetal start-up sets (pi_support.c, "Speed arm"). Only the fallback
 * when the measurement fails. */
#define ARM_HZ_NOMINAL      1000000000u
void uvm2_measure_e(void)
{
    uint32_t done = 0;
    uint32_t cpsr = irq_off();
    vectrexwrite(VIA_BASE | UVM2_VIA_T2CL, (uint8_t)(T2_COUNT & 0xFFu));
    vectrexwrite(VIA_BASE | UVM2_VIA_T2CH, (uint8_t)(T2_COUNT >> 8));
    const uint32_t t0 = ccnt();
    const uint32_t us0 = uvm2_now_us();
    uint32_t t1 = t0;
    while ((uint32_t)(uvm2_now_us() - us0) < T2_TIMEOUT_US) {
        if (vectrexread(VIA_BASE | UVM2_VIA_IFR) & VIA_IFR_T2) { t1 = ccnt(); done = 1; break; }
    }
    irq_restore(cpsr);
    uvm2_pitrex_bus.e_measured = done;
    uvm2_cycles_per_e_q8 = done
        ? (uint32_t)(((uint64_t)(t1 - t0) << 8) / T2_COUNT)
        : (uint32_t)(((uint64_t)ARM_HZ_NOMINAL << 8) / UVM2_BUS_HZ);
}

/* WHERE THE BOARD LATCHES A REQUEST, measured.
 *
 * After a write returns, a second one is requested `offset` CPU cycles later and the time
 * from one return to the next is taken. While the request still catches the coming cycle
 * that time is one period; once it is too late it is two. The offset where it changes is
 * the latch point, as seen from the return of the previous write — which is exactly the
 * reference the executor has.
 *
 * The register written is DDRA with the value it already holds: a write that changes
 * nothing, however many times it lands. */
#define LATCH_SPAN_PERIODS  2u        /* UVM2_PITREX_LATCH_STEPS offsets across this many periods */
#define LATCH_REPEATS       64u       /* writes averaged at each offset */
static void measure_latch_point(void)
{
    const uint32_t period = cpu_cycles(1);

    for (uint32_t s = 0; s < UVM2_PITREX_LATCH_STEPS; s++) {
        uint32_t offset = (period * LATCH_SPAN_PERIODS * s) / UVM2_PITREX_LATCH_STEPS;
        uint32_t total = 0;
        uint32_t cpsr = irq_off();
        for (uint32_t r = 0; r < LATCH_REPEATS; r++) {
            vectrexwrite(VIA_BASE | UVM2_VIA_DDRA, 0xFF);
            uint32_t t0 = ccnt();
            spin_until(t0, offset);
            vectrexwrite(VIA_BASE | UVM2_VIA_DDRA, 0xFF);
            total += ccnt() - t0;
        }
        irq_restore(cpsr);
        uvm2_pitrex_bus.latch_curve[s] = total / LATCH_REPEATS;
    }

    /* The first offset whose write takes half a period more than an immediate one is past
     * the latch point for the coming cycle. Compared against the immediate write, not
     * against one period: what two back-to-back writes cost is itself a result
     * (back_to_back), and it is not assumed to be one cycle. */
    const uint32_t base = uvm2_pitrex_bus.latch_curve[0];
    uint32_t found = 0;
    uvm2_pitrex_bus.back_to_back = base;
    uvm2_pitrex_bus.write_cycles = (base + period / 2u) / period;
    for (uint32_t s = 1; s < UVM2_PITREX_LATCH_STEPS && !found; s++) {
        if (uvm2_pitrex_bus.latch_curve[s] > base + period / 2u) {
            uvm2_pitrex_bus.latch_point = (period * LATCH_SPAN_PERIODS * s) / UVM2_PITREX_LATCH_STEPS;
            found = 1;
        }
    }
    uvm2_pitrex_bus.latch_found = found;
    /* Not found means every offset took the same cycle count: the model above does not
     * describe this board. Half a period is then the neutral guess, and latch_found = 0 is
     * on the card for whoever reads the log. */
    if (!found) uvm2_pitrex_bus.latch_point = period / 2u;
}

/* THE ARM'S CLOCK HAS TO HOLD STILL WHILE IT IS USED AS THE RULER.
 *
 * Everything the executor times is in CPU cycles, converted from bus cycles with what
 * uvm2_measure_e found. The baremetal start-up asks the firmware for 1 GHz, and the firmware
 * gets there when it gets there: a game on a Zero 2, 2026-12-11, measured 397.6 CPU cycles per E
 * (the ARM at ~600 MHz) and then, a moment later, two writes 1328 cycles apart — exactly two
 * bus periods at 1 GHz. So write_cycles came out 3 instead of the board's 2, every wait was
 * computed for the wrong clock, 120,000 writes a second slipped (2,000 on a good start) and
 * the picture came apart. Only on some starts: it depends on where the change falls.
 *
 * So: ask for the clock, wait until the firmware MEASURES it there (its "get clock rate"
 * answers what was asked, not what runs), and then measure E on both sides of the latch curve
 * and do it all again if the two disagree.
 *
 * THE FIRST ZERO KEEPS ITS OWN START (RASPPI 1): nothing of this was seen there, and the pictures
 * checked on that board were drawn with one measurement and no property calls. */
#if RASPPI != 1
#define ARM_CLOCK_ID          3u           /* BCM2835_VC_CLOCK_ID_ARM */
#define TAG_GET_MEASURED      0x00030047u
#define TAG_GET_THROTTLED     0x00030046u
#define ARM_SETTLE_US         500000u     /* the firmware's change takes well under this */
#define ARM_CLOSE_PERMILLE    20u         /* "there": within 2% of what was asked */
#define E_AGREE_PERMILLE      2u          /* E measured twice: the same to 0.2% */
#define MEASURE_TRIES         5u
#define MEM_COHERENT_REGION   0x3e00000u  /* the baremetal tree's page for property calls */
extern int32_t  lib_bcm2835_vc_set_clock_rate(uint32_t clock_id, uint32_t rate);  /* pi_support.c */
extern uint32_t lib_bcm2835_mailbox_write_read(uint8_t channel, uint32_t data);

static uint32_t property_get(uint32_t tag, uint32_t arg)
{
    volatile uint32_t *m = (volatile uint32_t *)(uintptr_t)MEM_COHERENT_REGION;
    m[0] = 8 * 4; m[1] = 0; m[2] = tag; m[3] = 8; m[4] = 4; m[5] = arg; m[6] = 0; m[7] = 0;
    PITREX_DSB();
    (void)lib_bcm2835_mailbox_write_read(8, MEM_COHERENT_REGION);
    if (m[1] != 0x80000000u) return 0;
    return tag == TAG_GET_THROTTLED ? m[5] : m[6];
}

static int close_to(uint32_t a, uint32_t b, uint32_t permille)
{
    const uint32_t d = a > b ? a - b : b - a;
    return (uint64_t)d * 1000u <= (uint64_t)b * permille;
}

static void arm_clock_steady(void)
{
    uvm2_pitrex_bus.arm_hz_before = property_get(TAG_GET_MEASURED, ARM_CLOCK_ID);
    (void)lib_bcm2835_vc_set_clock_rate(ARM_CLOCK_ID, ARM_HZ_NOMINAL);
    const uint32_t us0 = uvm2_now_us();
    uint32_t hz;
    do {
        hz = property_get(TAG_GET_MEASURED, ARM_CLOCK_ID);
    } while (!close_to(hz, ARM_HZ_NOMINAL, ARM_CLOSE_PERMILLE) && (uint32_t)(uvm2_now_us() - us0) < ARM_SETTLE_US);
    uvm2_pitrex_bus.arm_hz = hz;
    uvm2_pitrex_bus.throttled = property_get(TAG_GET_THROTTLED, 0);
}
#endif

void uvm2_bus_init(void)
{
    pitrex_ccnt_enable();      /* the Zero 1's start-up leaves it off (uvm2_pitrex_cpu.h) */
    uvm2_bus_halt();
    if (uvm2_pitrex_bus.init_result <= 0) return;
#if RASPPI == 1
    uvm2_pitrex_bus.stage = UVM2_PITREX_STAGE_MEASURE_E;
    uvm2_measure_e();
    uvm2_pitrex_bus.stage = UVM2_PITREX_STAGE_MEASURE_LATCH;
    measure_latch_point();
    uvm2_pitrex_bus.measure_tries = 1;
#else
    arm_clock_steady();
    uint32_t tries = 0;
    for (;;) {
        tries++;
        uvm2_pitrex_bus.stage = UVM2_PITREX_STAGE_MEASURE_E;
        uvm2_measure_e();
        const uint32_t e_before = uvm2_cycles_per_e_q8;
        uvm2_pitrex_bus.stage = UVM2_PITREX_STAGE_MEASURE_LATCH;
        measure_latch_point();
        uvm2_measure_e();
        if (!uvm2_pitrex_bus.e_measured || close_to(uvm2_cycles_per_e_q8, e_before, E_AGREE_PERMILLE)
            || tries >= MEASURE_TRIES)
            break;
    }
    uvm2_pitrex_bus.measure_tries = tries;
#endif
    uvm2_pitrex_bus.stage = UVM2_PITREX_STAGE_BUS_READY;
}

/* ── Command stream executor ──────────────────────────────────────────────── */

/* One command is one bus cycle plus `delay` more before the next one: the next write has
 * to RETURN delay + 1 cycles after this one did.
 *
 * WHAT THE BOARD ALLOWS, measured (hardware/pitrex/logs): an access is one cycle of E and
 * the board leaves one idle cycle before the next, even with the request held up through
 * it. So a write costs `write_cycles` = 2, not 1, and that is the board's logic, not the
 * way it is driven. Every period the request is raised past the latch point adds one more.
 * For the next write to return `gap` cycles after this one, the request goes up
 *
 *     (gap - write_cycles) periods  +  (latch_point - half a period)
 *
 * after this one returned: the middle of the window that takes that cycle.
 *
 * A COMMAND THAT ASKS FOR LESS THAN A WRITE COSTS RUNS LONG, AND NOTHING IS TAKEN BACK FOR IT.
 *
 * It used to be owed: what a command ran long by came out of the waits that followed, so that
 * the list's clock held. But the waits it came out of are not slack — the one after T1CH is
 * the ramp finishing, the one after the mux opens is the sample-and-hold charging — and a
 * write that lands inside them is Port A changing under a running ramp. Seen on the console
 * (2026-11-24): short strokes out of shape, spurs at the vertices, and with sound samples in
 * the list (six commands with no gap in a row, so six cycles owed) letters with their strokes
 * out of place and lines drawn as dots.
 *
 * So every wait is given whole, and the list is as long as it is. The builder counts the
 * same way (uvm2_draw.c, UVM2_CMD_MIN_CYCLES), so its filler still ends the frame on time.
 * `stretched` counts the commands that asked for less than a write costs. */
/* ── CORE 1 LEAVES THE BUS (going back to the menu, uvm2_pitrex_main.c) ───────
 * Core 0 asks; core 1 answers at the next place it would touch the bus — the start of a
 * list or of a controller read, never inside one — by going back to the baremetal kernel's
 * park loop, where the next program (the menu, another game) finds it. */
volatile uint32_t uvm2_pitrex_park_request;
void parkCore1(void);                                   /* libbaremetal, pi_support.c */

/* BEFORE IT PARKS, CORE 1 FORGETS THE CODE IT RAN. The next program is loaded by core 0 at
 * the same addresses, and core 0 empties ITS caches before starting it; core 1's instruction
 * cache still holds this program's code for those addresses, and so do its branch predictor
 * and its translations. Started again at the new program's entry it would run the old
 * program's instructions: the second game of a session came up with core 1 "running" and
 * never alive, and stayed black (logs of 2026-11-23: Black Widow, Lunar Lander, Tac/Scan). */
static inline void forget_code(void)
{
    __asm__ volatile("mcr p15, 0, %0, c7, c5, 0\n"      /* ICIALLU: this core's instruction cache */
                     "mcr p15, 0, %0, c7, c5, 6\n"      /* BPIALL:  its branch predictor */
                     "mcr p15, 0, %0, c8, c7, 0\n"      /* TLBIALL: its translations */
                     : : "r"(0) : "memory");
    PITREX_DSB();
    PITREX_ISB();
}

static inline void park_if_asked(void)
{
#ifdef UVM2_DUAL_CORE
    if (uvm2_pitrex_park_request && UVM2_CPUID == 1u) { forget_code(); parkCore1(); }
#endif
}

/* ── THE BOARD'S WRITE, IN PIECES ────────────────────────────────────────────
 * vectrexwrite (pitrexio-gpio.c) is: everything low, data and address out, LATCH_EN up, wait
 * for RDY to fall and rise, everything low, R/#W up. The board takes data and address on
 * LATCH_EN's rising edge. The list's executor needs the same accesses with the moment of
 * that edge in its own hands, so they are here one by one; the pins and the order are the
 * library's, without its barrier before each. The data pins are outputs already: the first command of every list goes out
 * through vectrexwrite, which sets them so if a read came before. */
#define GPIO_REG(off)   (*(volatile uint32_t *)(BCM_PERI_BASE + 0x200000u + (off)))
#define GPIO_SET0       GPIO_REG(0x1Cu)
#define GPIO_CLR0       GPIO_REG(0x28u)
#define GPIO_LEV0       GPIO_REG(0x34u)
#define PIN_RW          (1u << 13)
#define PIN_RDY         (1u << 24)
#define PIN_LATCH_EN    (1u << 25)
#define GPIO_ALL        0xFFFFFFFFu
/* data on GPIO 16-23; the address as vectrexwrite puts it: (0x30 | register) on GPIO 7-12 */
#define BUS_PINS(reg, data) (((uint32_t)(uint8_t)(data) << 16) | ((0x30u | ((reg) & 0x0Fu)) << 7))

/* ── THE CLOCK OF A LIST ─────────────────────────────────────────────────────
 * Every access is performed by the board on a cycle of E, so each write's return is a whole
 * number of periods after the one before, plus however long this code took to see RDY rise.
 *
 * The executor takes the moment each write returns as the reference for the next. That
 * moment is several GPIO accesses after the access itself (the polls of RDY, the two that
 * release the bus), and a GPIO access is not a fixed cost: MEASURED on a Zero 2 (2026-12-04,
 * Vexonian running its arcade's start-up test on core 0 while this core drew), 256 reads of
 * the level register took up to 18 % longer and a single one up to 0.7 of a period of E;
 * with core 0 doing nothing but walking 8 MB, 68 % and 2.1 periods. A loop in registers on
 * this core did not change at all: it is the path to the peripheral that waits behind the
 * other core's memory traffic, not this core's caches. A late return puts the next request
 * late, past the board's latch point, and that write takes a later cycle: 254 writes returned
 * more than half a period late in 19 seconds of that screen, none with core 0 idle, and the
 * picture — the same commands every frame — had strokes out of place for a frame.
 *
 * UVM2_PITREX_GRID = 1: the reference is the GRID, not the return. `ref` is where the
 * previous return belongs; this one is taken to the nearest whole period from it, and only
 * an eighth of what is left over goes into the grid (the period in CPU cycles is known to
 * 0.01 %, which is over a period in a long list). A return seen late no longer moves the
 * requests that follow it. `slipped` counts the writes that did not land on the cycle the
 * list asked for.
 *
 * UVM2_PITREX_EARLY = 1: data and address go out as soon as the previous write is done, so
 * when the moment comes there are two accesses left (R/#W down, LATCH_EN up) instead of
 * three.
 *
 * BOTH ARE 0 UNTIL A CONSOLE SAYS OTHERWISE. With both 0 this is the executor as it was,
 * with the board's accesses written out here instead of called (seen on the console to draw
 * as the library's call did, 2026-12-04). */
#ifndef UVM2_PITREX_GRID
#define UVM2_PITREX_GRID 0
#endif
#ifndef UVM2_PITREX_EARLY
#define UVM2_PITREX_EARLY 0
#endif
/* HOW LONG BEFORE THE LATCH POINT A DELAYED REQUEST GOES UP, in eighths of a period. 4 is the
 * middle of the window that takes the cycle wanted: as far from the cycle before as from the
 * one after. But what moves a request is a slow GPIO access, and that only ever makes it
 * LATE: with the grid as the reference there is next to nothing on the early side, so more
 * than 4 gives the late side the room. */
#ifndef UVM2_PITREX_AIM_EIGHTHS
#define UVM2_PITREX_AIM_EIGHTHS 4u
#endif
/* The same, changeable while a program runs (a tuner on the screen): read once per list. */
volatile int32_t uvm2_pitrex_aim_eighths = (int32_t)UVM2_PITREX_AIM_EIGHTHS;
/* UVM2_PITREX_EARLY, changeable while a program runs and read once per list: one image
 * compares the settings in the same scene and on the same start-up calibration.
 *   0  three accesses at the moment (everything low, data and address, LATCH_EN)
 *   1  data and address go out ahead: two at the moment (R/#W down, LATCH_EN)
 *   2  R/#W goes down ahead as well: LATCH_EN alone at the moment */
volatile int32_t uvm2_pitrex_early_mode = UVM2_PITREX_EARLY;
/* What the beam's core read there, when it was none of the three (a measuring aid: a value
 * that is not 0, 1 or 2 used to leave R/#W up and the list waiting for an access for ever). */
volatile int32_t uvm2_pitrex_early_mode_odd;
volatile uint32_t uvm2_pitrex_early_mode_odd_n;
/* WHICH WRITES SLIP (a measuring aid, read from outside): by VIA register, for the writes
 * that waited for their moment [0] and for those requested as soon as the one before was
 * done [1]; and how many writes of each kind there were at all. */
volatile uint32_t uvm2_pitrex_slip_reg[2][16], uvm2_pitrex_slip_writes[2];
/* ...and WHILE THE RAMP RUNS OR NOT. Timer 1 ends a ramp, so a write a cycle late only bends
 * the picture if it changes what the integrators see during one: by register, the writes
 * that landed inside a ramp (as the list times them: from a T1CH to its count running out),
 * and the slipped ones inside [1] and outside [0]. */
volatile uint32_t uvm2_pitrex_ramp_writes[16], uvm2_pitrex_ramp_slips[2][16];
/* A WRITE THE BOARD DOES TWICE. The board's sequencer is a flip-flop that toggles on every
 * falling edge of E while LATCH_EN is up (hardware/pitrex/board-docs, r1.net: IC3a, D = #Q):
 * one cycle driving the bus (RDY low), one not, and then the SAME write again if LATCH_EN is
 * still up -- the registers were clocked again when RDY rose. This code lowers LATCH_EN once
 * it has seen RDY rise, which leaves it one period less the polls; a GPIO access held back
 * that long by the other core's memory traffic and the write lands twice. Twice the same
 * DAC value is nothing; twice T1CH is a ramp started again, a stroke longer than its list.
 *   uvm2_pitrex_repeats[reg]   RDY found low again right after the bus was let go
 *   uvm2_pitrex_latch_drop     1 = LATCH_EN goes down as soon as RDY is seen to FALL (the
 *                              board finishes the cycle by itself: reset needs LATCH_EN low
 *                              AND the sequencer idle), a whole period earlier. Read once
 *                              per list. */
volatile uint32_t uvm2_pitrex_repeats[16];
volatile int32_t  uvm2_pitrex_latch_drop = 1;   /* seen on a console 2026-12-07 (MGS): the ghost strokes gone */
/* A LATE WRITE MADE ON PURPOSE (a measuring aid): with the program stopped nothing slips, and
 * the picture says what one slip does. One write in `every`, AT RANDOM, among those to a
 * register of `mask` (bit n = VIA register n) that follow a write to a register of
 * `prev_mask` (0 = any), is held back: kind 0, its request goes up a period late (the write
 * lands a cycle late); kind 1, its return is seen 0.7 of a period late (it was on time).
 * At random and not every n-th: a replayed list has a fixed length, and a fixed step can
 * fall on the same writes every pass -- a picture bent the same way each time, which the
 * eye does not see as a tremble (2026-12-07: a register "cleared" that way and was not). */
volatile uint32_t uvm2_pitrex_inject_mask, uvm2_pitrex_inject_prev_mask, uvm2_pitrex_inject_every,
                  uvm2_pitrex_inject_kind, uvm2_pitrex_injected;
/* ...and only the writes whose data, under data_mask, is data_value (0 and 0: any). */
volatile uint32_t uvm2_pitrex_inject_data_mask, uvm2_pitrex_inject_data_value;
/* 1 = look for them. The look is one more GPIO access after every write, which is enough to
 * put the requests that follow at once past the board's latch point (MGS, 2026-12-07: 300
 * slipped writes a second without it, 1100 with): a measuring mode, not to be left on. */
volatile int32_t  uvm2_pitrex_repeat_watch;
#define GRID_TRIM_SHIFT 3      /* an eighth of what the return is off by goes into the grid */

/* Wait until `span` CPU cycles after `from`, where `from` MAY STILL BE AHEAD: a return placed
 * on the grid can be a fraction of a period later than the moment it was seen. spin_until
 * compares unsigned, takes a reference in the future for one 4 seconds in the past, and
 * returns at once: every wait that followed such a return was skipped (console 2026-12-04:
 * up to 96 writes of a list off their cycle, one by 211 cycles, the picture in pieces). */
static inline void spin_until_from(uint32_t from, uint32_t span)
{
    while ((int32_t)(ccnt() - from) < (int32_t)span) { }
}

uint32_t uvm2_exec(const uint8_t *cmds, uint32_t count)
{
    park_if_asked();
    if (count == 0u) return 0;
    const uint32_t period = cpu_cycles(1);
    const uint32_t write_cycles = uvm2_pitrex_bus.write_cycles;
    /* May be negative (a latch point earlier than that after the return). */
    const int32_t latch_drop = uvm2_pitrex_latch_drop, repeat_watch = uvm2_pitrex_repeat_watch;
    const uint32_t inj_mask = uvm2_pitrex_inject_every ? uvm2_pitrex_inject_mask : 0u;
    const uint32_t inj_every = uvm2_pitrex_inject_every, inj_kind = uvm2_pitrex_inject_kind;
    const uint32_t inj_prev = uvm2_pitrex_inject_prev_mask ? uvm2_pitrex_inject_prev_mask : 0xFFFFu;
    static uint32_t s_inj_rng = 0x2545F491u;
    const uint32_t inj_dmask = uvm2_pitrex_inject_data_mask & 0xFFu, inj_dval = uvm2_pitrex_inject_data_value & inj_dmask;
    uint32_t prev_reg = 16u;                            /* (the first command of a list has none) */
    const int32_t lead = (int32_t)uvm2_pitrex_bus.latch_point
                       - (int32_t)((period * (uint32_t)uvm2_pitrex_aim_eighths) / 8u);
    uint32_t cycles = 0, stretched = 0, slipped = 0, late_max = 0, ramp_end = 0;
    static uint32_t s_t1_low;
#if !UVM2_PITREX_GRID
    uint32_t ramp_ref = 0, ramp_from = 0;               /* when the ramp's T1CH returned; its cycle in the list */
#endif
    int32_t early = uvm2_pitrex_early_mode;
    if (early < 0 || early > 2) { uvm2_pitrex_early_mode_odd = early; uvm2_pitrex_early_mode_odd_n++; early = UVM2_PITREX_EARLY; }
    uint32_t cpsr = irq_off();

    /* The first command, whole: it sets the data pins as outputs if a read came before. */
    uint32_t v     = (uint32_t)cmds[0] | ((uint32_t)cmds[1] << 8) | ((uint32_t)cmds[2] << 16);
    uint32_t out   = UVM2_CMD_REG_DATA(v);
    uint32_t delay = UVM2_CMD_DELAY(v);
    cmds += 3;
    vectrexwrite(VIA_BASE | (out >> 8), (uint8_t)out);
    uint32_t ref = ccnt();
    prev_reg = (out >> 8) & 0xFu;
#if UVM2_PITREX_GRID
    const uint32_t q8 = uvm2_cycles_per_e_q8;
    uint32_t frac = 0;
#endif

    while (--count) {
        /* Cycles from the previous write to this one: what the list wants, never less than
         * a write costs. */
        const uint32_t wanted = delay + 1u;
        const uint32_t gap = wanted > write_cycles ? wanted : write_cycles;
        if (wanted < write_cycles) stretched++;
        cycles += gap;

        v     = (uint32_t)cmds[0] | ((uint32_t)cmds[1] << 8) | ((uint32_t)cmds[2] << 16);
        out   = UVM2_CMD_REG_DATA(v);
        delay = UVM2_CMD_DELAY(v);
        cmds += 3;
        /* The list was written by the other core, so every line of it is a miss on this one.
         * Asked for ahead, the miss is over before the command is needed (the same screen:
         * 254 late returns without this, 95 with it and nothing else changed). */
        __builtin_prefetch(cmds + 64, 0, 3);
        __builtin_prefetch(cmds + 128, 0, 3);

        if (early) {
            GPIO_SET0 = BUS_PINS(out >> 8, out);        /* nothing looks before LATCH_EN */
            if (early == 2) GPIO_CLR0 = PIN_RW;
        }
        if (wanted > write_cycles) {
            const int32_t span = (int32_t)cpu_cycles(wanted - write_cycles) + lead;
            if (span > 0) spin_until_from(ref, (uint32_t)span);
        }
        int inject = 0;
        if ((inj_mask & (1u << ((out >> 8) & 0xFu))) && ((inj_prev >> prev_reg) & 1u) && (out & inj_dmask) == inj_dval) {
            s_inj_rng ^= s_inj_rng << 13; s_inj_rng ^= s_inj_rng >> 17; s_inj_rng ^= s_inj_rng << 5;
            if (s_inj_rng % inj_every == 0u) { inject = 1; uvm2_pitrex_injected++; }
            if (inject && inj_kind == 0u) { const uint32_t t = ccnt(); spin_until_from(t, period); }
        }
        prev_reg = (out >> 8) & 0xFu;
        if (early == 1) GPIO_CLR0 = PIN_RW;
        else if (early == 0) {
            GPIO_CLR0 = GPIO_ALL;                       /* vectrexwrite's own order */
            GPIO_SET0 = BUS_PINS(out >> 8, out);
        }
        GPIO_SET0 = PIN_LATCH_EN;
        while (GPIO_LEV0 & PIN_RDY) { }                 /* the access starts */
        if (latch_drop) GPIO_CLR0 = PIN_LATCH_EN;       /* it will not start another */
        while (!(GPIO_LEV0 & PIN_RDY)) { }              /* and is done */
        GPIO_CLR0 = GPIO_ALL;
        GPIO_SET0 = PIN_RW;
        if (inject && inj_kind == 1u) { const uint32_t t = ccnt(); spin_until_from(t, period * 7u / 10u); }
        const uint32_t seen = ccnt();
        if (repeat_watch && !(GPIO_LEV0 & PIN_RDY)) {   /* driving the bus again: the write, twice */
            uvm2_pitrex_repeats[(out >> 8) & 0xFu]++;
            while (!(GPIO_LEV0 & PIN_RDY)) { }
        }

#if UVM2_PITREX_GRID
        /* where this return belongs: the whole period nearest to where it was seen */
        const uint32_t step = gap * q8 + frac;
        uint32_t due = ref + (step >> 8);
        frac = step & 0xFFu;
        int32_t off = (int32_t)(seen - due);
        uint32_t moved = 0;
        while (off >  (int32_t)(period / 2u)) { due += period; off -= (int32_t)period; moved++; }
        const uint32_t late_by = moved * period;
        while (off < -(int32_t)(period / 2u)) { due -= period; off += (int32_t)period; moved++; }
        const uint32_t reg = (out >> 8) & 0xFu;
        const uint32_t in_ramp = (int32_t)(ramp_end - cycles) > 0;
        {
            if (in_ramp) uvm2_pitrex_ramp_writes[reg]++;
            if (moved) {
                slipped++; if (moved > late_max) late_max = moved;
                uvm2_pitrex_slip_reg[wanted > write_cycles ? 0 : 1][reg]++;
                uvm2_pitrex_ramp_slips[in_ramp][reg]++;
            }
            if (reg == 0x4u) s_t1_low = out & 0xFFu;
            else if (reg == 0x5u) ramp_end = cycles + (((out & 0xFFu) << 8) | s_t1_low) + 2u;
        }
        uvm2_pitrex_slip_writes[wanted > write_cycles ? 0 : 1]++;
        ref = due + (uint32_t)(off / (1 << GRID_TRIM_SHIFT));
        /* A LATE WRITE INSIDE A RAMP IS LATE ALONE. Timer 1 runs on whatever we do, so the writes
         * after it belong where the list put them, not behind the late one: counted from it, each
         * slip moved the rest of the ramp by a cycle, and they added up. One sweep draws a whole
         * row of text, a write every 18 cycles: the five rows of a line, each with slips of its
         * own, came apart towards its end, the first letters good and the last ones not readable
         * (Aklabeth in the Vectrex emulator, a Zero 1, 2026-12-18; the same picture came out of
         * the list simulated with one write in ten late). Not T1CH: the ramp starts when it lands. */
        if (late_by && in_ramp && reg != 0x5u) ref -= late_by;
#else
        ref = seen;
        /* A LATE WRITE INSIDE A RAMP IS LATE ALONE. Timer 1 runs on whatever we do, so the writes
         * after it belong where the list put them, not behind the late one: counted from it, each
         * slip moved the rest of the ramp by a cycle, and they added up. One sweep draws a whole
         * row of text, a write every 18 cycles: the five rows of a line, each with slips of its
         * own, came apart towards its end, the first letters good and the last ones not readable
         * (Aklabeth in the Vectrex emulator, a Zero 1, 2026-12-18; the same picture came out of
         * the list simulated with one write in ten late). So within a ramp the time is counted
         * from the T1CH that opened it. */
        {
            const uint32_t reg = (out >> 8) & 0xFu;
            if (reg == 0x4u) s_t1_low = out & 0xFFu;
            else if (reg == 0x5u) {
                ramp_end = cycles + (((out & 0xFFu) << 8) | s_t1_low) + 2u;
                ramp_ref = seen; ramp_from = cycles;
            } else if ((int32_t)(ramp_end - cycles) > 0) {
                int32_t off = (int32_t)(seen - ramp_ref - cpu_cycles(cycles - ramp_from));
                uint32_t moved = 0;
                while (off > (int32_t)(period / 2u)) { off -= (int32_t)period; moved++; }
                if (moved) { ref -= moved * period; slipped++; if (moved > late_max) late_max = moved; }
            }
        }
#endif
    }
    /* the last command's own wait: nothing follows it in this list */
    {
        const uint32_t wanted = delay + 1u;
        const uint32_t gap = wanted > write_cycles ? wanted : write_cycles;
        if (wanted < write_cycles) stretched++;
        cycles += gap;
        if (wanted > write_cycles) spin_until_from(ref, cpu_cycles(wanted - write_cycles));
    }

    irq_restore(cpsr);
    uvm2_pitrex_bus.stretched = stretched;
    uvm2_pitrex_bus.slipped   = slipped;
    uvm2_pitrex_bus.slipped_total += slipped;
    uvm2_pitrex_bus.late_max  = late_max;
    uvm2_pitrex_bus.stage = UVM2_PITREX_STAGE_DRAWING;
#ifndef UVM2_DUAL_CORE
    /* One core: the controllers are read here, where the cartridges' core 1 reads them. */
    uvm2_pitrex_between_lists();
#endif
    return cycles;
}

void uvm2_bus_delay(uint32_t cycles)
{
    spin_until(ccnt(), cpu_cycles(cycles));
}

/* ── Single accesses ──────────────────────────────────────────────────────── */

void uvm2_via_write(uint32_t reg, uint32_t data)
{
    park_if_asked();
    uvm2_single_cycles += 1u;           /* BEFORE it: uvm2_gap_pitrex.c's interrupt keeps off when this has moved */
    __asm__ volatile("" : : : "memory");
    vectrexwrite(VIA_BASE | (reg & 0xFu), (uint8_t)data);
}

/* A READ THAT COMES BACK WRONG, ONCE IN A WHILE. MGS, 2026-12-07, pad untouched: every minute
 * or so one blank's buttons read 0xF1 or 0x76 pressed (raw 0x0E, 0x89) or a stick direction
 * came on for one blank -- the title's attract was cut short by them. The board library
 * samples the data pins after it sees RDY go up, when the board has already stopped driving
 * them; an access to the GPIO held up there reads what is left on the pins. That is the
 * suspected cause, not a measured one.
 *
 * So a read of a port or of its direction, which costs nothing to repeat, is made twice,
 * and a third time when the two differ (two of three). uvm2_pitrex_read_differ counts those:
 * if the phantom presses stop and this counts at their rate, the reads were it.
 * uvm2_pitrex_read_twice = 0 is the single read again. */
volatile uint32_t uvm2_pitrex_read_twice = 1, uvm2_pitrex_read_differ, uvm2_pitrex_read_differ_last;

uint8_t uvm2_via_read(uint32_t reg)
{
    park_if_asked();
    reg &= 0xFu;
    uvm2_single_cycles += 1u;
    __asm__ volatile("" : : : "memory");
    uint8_t v = vectrexread(VIA_BASE | reg);
    if (uvm2_pitrex_read_twice && reg <= UVM2_VIA_DDRA) {
        const uint8_t w = vectrexread(VIA_BASE | reg);
        uvm2_single_cycles += 1u;
        if (w != v) {
            const uint8_t x = vectrexread(VIA_BASE | reg);
            uvm2_single_cycles += 1u;
            uvm2_pitrex_read_differ++;
            uvm2_pitrex_read_differ_last = reg << 24 | (uint32_t)v << 16 | (uint32_t)w << 8 | x;
            v = x == v ? v : w;         /* x matches one of them, or nothing is known: the later */
        }
    }
    return v;
}

/* THE RESET BUTTON, NOT ONE BAD READ. The reads above can come back wrong, and a single one
 * that lost the mark sent a program to the menu with nobody at the button (the suspected cause
 * of the emulator leaving by itself after four seconds, 2026-12-18: no fault kept, no buttons
 * down). A real reset clears the bit for good, as nothing but the start-up (and core 1, once
 * it has said so) writes it: so it is read again, apart in time, and one read that finds the
 * mark is proof that there was no reset. */
#define RESET_CONFIRM_READS 5u
#define RESET_CONFIRM_US    100u
volatile uint32_t uvm2_pitrex_reset_doubted;

int uvm2_pitrex_reset_pressed(void)
{
    if (uvm2_via_read(UVM2_VIA_IER) & UVM2_PITREX_RESET_MARK) return 0;
    for (uint32_t i = 0; i < RESET_CONFIRM_READS; i++) {
        const uint32_t t0 = uvm2_now_us();
        while ((uint32_t)(uvm2_now_us() - t0) < RESET_CONFIRM_US) { }
        if (uvm2_via_read(UVM2_VIA_IER) & UVM2_PITREX_RESET_MARK) { uvm2_pitrex_reset_doubted++; return 0; }
    }
    return 1;
}
