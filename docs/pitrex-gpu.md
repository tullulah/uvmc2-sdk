# The PiTrex's GPU as a depth rasteriser

The Raspberry Pi Zero 2 on a PiTrex has a 3D unit (VideoCore IV, "V3D") that nothing else
uses. The SDK drives it for one job: **filling a depth buffer**. A vector game that removes
hidden lines needs exactly that. It fills every face into a depth buffer, then keeps the parts
of each stroke that are not behind something. On the ARM the fill was 15 ms a frame for a 3D
scene of ~10000 triangles. On the GPU it is about 2-3 ms, and most of the ARM's time goes into
writing the vertices.

`pitrex/uvm2_pitrex_v3d.h` is the whole API. This page covers how to build with it, what goes in
and what comes out, and the rules that keep the unit from hanging.

## What it does, and what it does not

Triangles go in **already in screen space**: x and y in pixels of the buffer, and a depth z from
0 (near) to 1 (far). The output is one 32-bit word per pixel, stored row by row:

| Bits  | What                                                                                  |
|-------|---------------------------------------------------------------------------------------|
| 23..0 | the nearest depth that landed on the pixel, 0 = near, `0xFFFFFF` = far and background |
| 31..24 | the **tag** (0..255) of the triangle that won the pixel; 0 for the background        |

The tag is yours to choose. A typical use gives each object its own tag, so the hidden-line
test can tell "behind another object" from "behind a face of the same object" (an object's own
silhouette edges sit exactly on its own faces).

It does **not** transform, light, texture or clip to the near plane. Projection and near-plane
clipping are the caller's job, and every vertex must stay inside the unit's coordinate range
(below).

## Building it in

The driver is one file, and the PiTrex makefile fragment does not add it on its own. Add it to
your sources:

```make
SRCS += $(UVMC2_SDK)/pitrex/uvm2_pitrex_v3d.c
```

The driver keeps all of the unit's memory in one static block (control lists, tile memory,
vertices, indices, the output buffer). Its size follows four limits, which you can override on
the command line:

| Define               | Default | What it bounds                                          |
|----------------------|---------|---------------------------------------------------------|
| `UVM2_V3D_MAX_W`     | 512     | buffer width in pixels (rounded up to 64-pixel tiles)   |
| `UVM2_V3D_MAX_H`     | 384     | buffer height in pixels                                 |
| `UVM2_V3D_MAX_VERTS` | 65536   | vertices per frame (indices are 16-bit, so 65536 is the ceiling) |
| `UVM2_V3D_MAX_TRIS`  | 65536   | triangles per frame                                     |

With the defaults the block is about 3.7 MB. A game whose depth buffer is 256 x 192 saves most
of the output buffer with `-DUVM2_V3D_MAX_W=256 -DUVM2_V3D_MAX_H=192`. The block has to sit
below 256 MB (the unit's pointers share their top four bits), which a static array in a PiTrex
program always does.

## Using it

```c
#include "uvm2_pitrex_v3d.h"

static int gpu_ok;

void depth_init(void)
{
    gpu_ok = uvm2_v3d_init() == 0;          /* once, at start-up */
    printf("%s\n", uvm2_v3d_report());      /* what it found: say it in your log */
}

/* once a frame, after projecting and clipping */
const uint32_t *depth_fill(const uvm2_v3d_vert *v, int nv, const uint16_t *idx, int nt)
{
    if (!gpu_ok)
        return 0;                           /* fill on the ARM instead */
    const uint32_t *zb = uvm2_v3d_frame(256, 192, v, nv, idx, nt);
    if (!zb) {
        printf("%s\n", uvm2_v3d_report()); /* why */
        gpu_ok = 0;                         /* and stay on the ARM from now on */
    }
    return zb;
}

/* the test for one point of a stroke: visible if nothing nearer covers it */
static int visible(const uint32_t *zb, int x, int y, float z, unsigned tag)
{
    const uint32_t w = zb[y * uvm2_v3d_stride() + x];
    const uint32_t depth = w & 0xFFFFFFu;
    if ((w >> 24) == tag)                   /* its own object's face: allow a margin */
        return z * 16777215.0f <= depth + 64;
    return z * 16777215.0f <= depth;
}
```

`uvm2_v3d_frame` is **synchronous**. It builds the unit's lists, runs it, waits for the frame
and returns the buffer, which stays valid until the next call. It returns 0 when the frame does
not fit the limits or the unit failed. `uvm2_v3d_report()` then says which, in one line.

### Without the copy

`uvm2_v3d_frame` converts your vertices into the unit's format, and with thousands of
triangles a frame that conversion costs milliseconds. To skip it, write the vertices straight
into the unit's memory and send only the counts:

```c
int max_v, max_t;
uint32_t *vm = uvm2_v3d_vertex_memory(&max_v);   /* UVM2_V3D_VERT_WORDS words a vertex */
uint16_t *im = uvm2_v3d_index_memory(&max_t);    /* three indices a triangle */

int nv = 0, nt = 0;
/* for each triangle, while nv + 3 <= max_v and nt < max_t: */
    uvm2_v3d_pack(vm + nv * UVM2_V3D_VERT_WORDS, x0, y0, z0, tag / 255.0f);
    /* ...the other two vertices... */
    im[nt * 3 + 0] = nv; im[nt * 3 + 1] = nv + 1; im[nt * 3 + 2] = nv + 2;
    nv += 3; nt++;

const uint32_t *zb = uvm2_v3d_frame_packed(256, 192, nv, nt);
```

Count the triangles that did not fit, instead of dropping them silently: a missing triangle is a
hole through which hidden lines show.

## The rules

**Keep x and y inside -2048..2047.** The unit takes vertex positions as 12.4 fixed point, and a
value outside that range wraps around. A triangle that crosses the near plane can project to
enormous coordinates. Clip it to the near plane in 3D first, then clip it to a guard band around
the buffer in 2D (for example 1024 pixels past each edge). The unit cuts what lies outside the
buffer itself.

**Give it a depth that is linear on the screen.** The unit interpolates z linearly across a
triangle in screen space, with no perspective correction (the packed 1/w is always 1). A
function of 1/w is linear on the screen, while view-space depth is not. `z = 1 - k / w` works,
with k the near-plane distance (or a fraction of it), so that z stays within 0..1.

**Both faces are filled.** Back faces are not culled. Cull them before sending if you need to.

**The tag is per triangle.** Give a triangle's three vertices the same tag, because the unit
interpolates it like any other varying.

**A hung unit stays hung until the console's power goes off.** The reset button restarts the
ARM, not the GPU. When a frame does not finish (`binning did not finish`, `rendering did not
finish`) the driver resets what it can and returns 0. Stop using the unit at that point, as in
the example above. The unit cannot be trusted again until a power cycle.

**Tile memory is finite.** The binner gets 512 KB of tile memory, plus 512 KB more once if it
runs out, the way the Linux driver handles it. A frame dense enough to need more fails with
`binning did not finish`. If you see it, send fewer triangles or set a smaller buffer.

**Do not change the fragment shader casually.** The one in the driver is the variant found to
keep drawing frame after frame. A shader without its varyings and its explicit scoreboard wait
hung the unit after one or two frames, and each such hang costs a power cycle. If you do change
it, change one thing per power-on.

## What it costs

These figures were measured on the console with a 256 x 192 buffer:

| Work                                                       | Time                      |
|------------------------------------------------------------|---------------------------|
| 10000 triangles, the unit's own work (bin + render)        | 5.8 ms                    |
| writing 10000 triangles' vertices through `uvm2_v3d_frame` | about 3 ms of ARM time    |
| a 3D scene, depth fill on the ARM                          | 14.6 ms                   |
| the same scene with the packed path                        | 3.3 ms ARM + 2.3 ms GPU   |

`uvm2_v3d_last_times()` gives the last frame's split, in microseconds: building the lists,
binning, rendering, and making the result visible to the ARM. Log it next to your own frame
timings.

## How it works

The driver needs no Linux driver and no firmware memory. It powers the unit through the
firmware mailbox, then runs one bin and one render job per frame from control lists kept in the
program's own RAM. The unit reads that RAM through the bus alias that bypasses its own L2 cache.
The ARM cleans its data cache over everything the unit will read before each job, and
invalidates it over the output after.

The fragment shader writes each fragment's depth to the depth buffer and also, with the tag in
the top byte, to the colour buffer. The colour buffer is what comes back, in plain raster order:
the depth test masks it exactly as it masks the depth.

The sources were Broadcom's *VideoCore IV 3D Architecture Reference Guide* (AG100, 2013), the
Linux `vc4` driver, and the bare-metal examples by PeterLemon and LdB-ECM. The shader is the one
from LdB-ECM's examples.
