/* uvm2_gap_pitrex.c — recorded sound while the first Zero's one core is not drawing.
 *
 * Samples go to the PSG inside the draw list (uvm2_smp.h). With one core the list is not on
 * the bus while the program works out its next picture, and no sample went out then: Slug on a
 * Zero 1, 5 ms of every 20, sounded at two thirds of its speed (21700 samples a second of
 * 32000, console 2027-01-01). To skip those samples would put the speed right and leave a hole
 * 50 times a second, which is a buzz.
 *
 * So a timer interrupt writes them. The bus is free just then, and which samples they are is
 * settled when the list ends (uvm2_smp_gap), for as long as the program took the last time: the
 * list being built meanwhile carries the ones that come after. If the program takes longer, the
 * last value stays; if less, a few are not heard.
 *
 * Interrupts are on only from the end of a list to the start of the next.
 */
#include <stdint.h>
#include "uvm2_pitrex_cpu.h"
#include "uvm2_bus.h"
#include "uvm2_pitrex.h"
#include "uvm2_smp.h"
#include "baremetal/pitrexio-gpio.h"

#ifndef UVM2_DUAL_CORE
#define REG(at)       (*(volatile uint32_t *)(UVM2_PITREX_PERI_BASE + (at)))
#define TIMER_STATUS  REG(0x3000u)          /* the BCM's system timer, 1 MHz */
#define TIMER_NOW     REG(0x3004u)
#define TIMER_AT      REG(0x3010u)          /* its compare 1: 0 and 2 are the GPU's */
#define TIMER_BIT     2u
#define IRQ_PENDING1  REG(0xB204u)
#define IRQ_PENDING2  REG(0xB208u)
#define IRQ_ENABLE1   REG(0xB210u)
#define IRQ_DISABLE1  REG(0xB21Cu)
#define IRQ_DISABLE2  REG(0xB220u)
#define IRQ_DISABLE0  REG(0xB224u)
#define IRQ_VECTOR    (*(volatile uint32_t *)0x38u)     /* its address, after the eight instructions at 0 */

#define VIA           0xD000u
#define PB_OFF        UVM2_PB_IDLE          /* the ramp shut and the mux apart: Port A moves nothing */
#define PB_ADDRESS    (PB_OFF | 0x18u)
#define PB_DATA       (PB_OFF | 0x10u)

#define STEP_US       (1000000u / UVM2_SMP_HZ)
#define LONGEST_US    16000u                /* a program slower than this has holes: it draws late, too */
#define STEPS         (LONGEST_US / STEP_US)

extern uint32_t uvm2_single_cycles;         /* uvm2_bus_pitrex.c: moves with each access by the program */

static uint8_t  s_level[STEPS];
static volatile uint32_t s_n, s_next;
static uint32_t s_touched, s_porta, s_portb;
static int      s_on;
static uint32_t s_stack[256] __attribute__((aligned(8)));
uint32_t        uvm2_gap_written, uvm2_gap_yielded, uvm2_gap_late;      /* since the start */

static void out(uint32_t reg, uint32_t v) { vectrexwrite(VIA | reg, (uint8_t)v); }

__attribute__((interrupt("IRQ"))) static void tick(void)
{
    if (!(TIMER_STATUS & TIMER_BIT)) {      /* somebody else's, whom nobody here serves: never again */
        IRQ_DISABLE1 = IRQ_PENDING1 & ~TIMER_BIT;
        IRQ_DISABLE2 = IRQ_PENDING2;
        IRQ_DISABLE0 = 0xFFu;
        PITREX_DSB();
        return;
    }
    TIMER_STATUS = TIMER_BIT;
    const uint32_t now = TIMER_NOW;
    uint32_t at = TIMER_AT + STEP_US;
    while ((int32_t)(at - now) < 4) { at += STEP_US; s_next++; uvm2_gap_late++; }     /* the time that went by is not made up */
    TIMER_AT = at;
    if (s_next >= s_n) { IRQ_DISABLE1 = TIMER_BIT; PITREX_DSB(); return; }
    const uint32_t v = s_level[s_next++];
    if (uvm2_single_cycles != s_touched) {  /* the program is talking to the PSG: not in the middle of it */
        s_touched = uvm2_single_cycles;
        uvm2_gap_yielded++;
    } else {
        out(UVM2_VIA_PORTA, UVM2_SMP_REG); out(UVM2_VIA_PORTB, PB_ADDRESS); out(UVM2_VIA_PORTB, PB_OFF);
        out(UVM2_VIA_PORTA, v);            out(UVM2_VIA_PORTB, PB_DATA);    out(UVM2_VIA_PORTB, PB_OFF);
        uvm2_gap_written++;
    }
    PITREX_DSB();
}

/* a list has ended: `us` is what the program is expected to take */
void uvm2_gap_sound_start(uint32_t us)
{
    if (s_on || !uvm2_smp_active() || us < STEP_US) return;
    s_n = (uint32_t)uvm2_smp_gap(us > LONGEST_US ? LONGEST_US : us, STEP_US, s_level, (int)STEPS);
    s_next = 0;
    if (!s_n) return;
    s_porta = uvm2_via_read(UVM2_VIA_PORTA);
    s_portb = uvm2_via_read(UVM2_VIA_PORTB);
    s_touched = uvm2_single_cycles;
    __asm__ volatile("cps #0x12\n mov sp, %0\n cps #0x13" : : "r"(s_stack + sizeof s_stack / sizeof s_stack[0]) : "memory");
    IRQ_VECTOR = (uint32_t)tick;
    TIMER_STATUS = TIMER_BIT;
    TIMER_AT = TIMER_NOW + STEP_US / 2u;
    IRQ_ENABLE1 = TIMER_BIT;
    PITREX_DSB(); PITREX_ISB();
    s_on = 1;
    __asm__ volatile("cpsie i" : : : "memory");
}
/* the bus is about to be used, or the program is leaving */
void uvm2_gap_sound_stop(void)
{
    if (!s_on) return;
    __asm__ volatile("cpsid i" : : : "memory");
    IRQ_DISABLE1 = TIMER_BIT;
    TIMER_STATUS = TIMER_BIT;
    PITREX_DSB();
    s_on = 0;
    out(UVM2_VIA_PORTA, s_porta);           /* as the last list left them: the next one counts on it */
    out(UVM2_VIA_PORTB, s_portb);
}
#endif
