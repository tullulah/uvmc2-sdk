/* Where the beam stops along a circle: the SDK's own curve code, run on the computer.
 * Built by figures.py; with BENT_DEBUG set, uvm2_draw.c says how each segment starts and ends.
 *     stops JOINS OFF_Y RADIUS        (the first two are uvm2_bent_joins and uvm2_bent_off_y) */
#include <stdlib.h>
#include "uvm2_bus.h"
#include "uvm2_draw.h"

extern volatile int uvm2_bent_joins, uvm2_bent_off_y, uvm2_curve_bent;
uvm2_stats_t uvm2_stats;
uint32_t uvm2_exec(const uint8_t *cmds, uint32_t count) { (void)cmds; (void)count; return 0; }

static void at(void *ctx, float t, float *x, float *y)
{
    const float r = *(const float *)ctx;
    *x = r * uvm2_fcos(t);
    *y = r * uvm2_fsin(t);
}

int main(int argc, char **argv)
{
    if (argc < 4) return 2;
    float r = (float)atof(argv[3]);
    uvm2_bent_joins = atoi(argv[1]);
    uvm2_bent_off_y = atoi(argv[2]);
    uvm2_curve_bent = 1;
    uvm2_draw_init();
    uvm2_frame_begin();
    uvm2_draw_intensity(90);
    uvm2_bz_begin();
    uvm2_bz_fn(at, &r, 0.0f, 6.2831853f, 4);
    uvm2_bz_draw();
    return 0;
}
