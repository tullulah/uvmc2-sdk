/* uvm2_pitrex_v3d.h -- the Zero 2's 3D unit (VideoCore IV V3D) as a DEPTH RASTERISER.
 *
 * WHAT IT IS FOR. A vector game removes hidden lines with a depth buffer: every face is
 * filled into it, and each stroke keeps the stretches that are not behind something. Filling
 * it is a graphics card's job, and the Zero 2 has one sitting idle; on the ARM it was 15 ms a
 * frame of a 3D game with ~10000 triangles (2026-12-09). This fills it there, in parallel
 * with the ARM.
 *
 * WHAT IT DOES. Triangles already in screen space (pixels, depth 0..1, smaller is nearer)
 * go in; a buffer of 32-bit words comes out, row by row, holding each pixel's nearest depth
 * as 24 bits (0 = the near plane, 0xFFFFFF = the far one and the background) and, in the
 * top byte, the tag of the triangle that won it (0 for the background): which object is
 * where, for a hidden-line test that treats an object's own outline apart. No colour,
 * no textures, no clipping: the caller clips to the near plane and keeps x, y on the
 * buffer (the unit takes -2048..2047, and the window is cut to the buffer).
 *
 * HOW, in short (the sources: Broadcom's VideoCore IV 3D Architecture Reference Guide,
 * AG100, 2013; the Linux vc4 driver; PeterLemon's and LdB-ECM's bare-metal examples -- the
 * shader is LdB's, the one that keeps drawing frame after frame): no driver and no
 * firmware memory. The control lists, vertices and the one fragment shader live in this
 * program's RAM and the unit reads them through the bus's uncached alias (0xC0000000);
 * the ARM cleans its cache over them before each frame and invalidates it over the result
 * after. The shader writes the fragment's Z to the depth buffer AND (with the tag) to the colour buffer,
 * which is stored in plain raster order -- the colour store is the proven way out, and the
 * depth test masks it exactly as it masks the depth.
 *
 * A unit that hangs (a bad list or shader) stays hung until the console's power goes: the
 * reset button restarts the ARM only, and no reset found yet frees its QPUs.
 *
 *   uvm2_v3d_init()                       once; 0 = the unit answered
 *   uvm2_v3d_frame(w, h, v, nv, idx, nt)  fills, waits, returns the buffer (0 = it failed)
 */
#ifndef UVM2_PITREX_V3D_H
#define UVM2_PITREX_V3D_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The largest buffer, in whole 64x64 tiles; vertices and triangles a frame. Override with -D. */
#ifndef UVM2_V3D_MAX_W
#define UVM2_V3D_MAX_W 512
#endif
#ifndef UVM2_V3D_MAX_H
#define UVM2_V3D_MAX_H 384
#endif
#ifndef UVM2_V3D_MAX_VERTS
#define UVM2_V3D_MAX_VERTS 65536
#endif
#ifndef UVM2_V3D_MAX_TRIS
#define UVM2_V3D_MAX_TRIS 65536
#endif

typedef struct { float x, y, z; uint32_t tag; } uvm2_v3d_vert;	/* pixels; depth 0 (near) .. 1 (far); tag 0..255, the same on a triangle's three */

/* Powers the unit on and checks it is there. 0 = it answered; negative = it did not, and
 * every later call fails. Says what it found through uvm2_v3d_report(). */
int uvm2_v3d_init(void);

/* Fills a w x h depth buffer with nt triangles (three indices each into v). Waits for it and
 * returns the buffer (row y starts at y * uvm2_v3d_stride() words), or 0 if the unit failed
 * or the frame does not fit; the reason is in uvm2_v3d_report(). */
const uint32_t *uvm2_v3d_frame(int w, int h, const uvm2_v3d_vert *v, int nv,
                               const uint16_t *idx, int nt);
int uvm2_v3d_stride(void);	/* words a row */

/* THE SAME WITHOUT A COPY: the caller writes its vertices straight into the unit's own
 * memory, packed (uvm2_v3d_pack), and its indices beside them, then says how many. A game
 * with thousands of triangles a frame spends milliseconds on uvm2_v3d_frame's conversion;
 * this skips it. Up to *max_verts vertices and *max_tris triangles. */
#define UVM2_V3D_VERT_WORDS 6
uint32_t *uvm2_v3d_vertex_memory(int *max_verts);
uint16_t *uvm2_v3d_index_memory(int *max_tris);
const uint32_t *uvm2_v3d_frame_packed(int w, int h, int nv, int nt);
/* One vertex as the unit reads it: x, y in 12.4 (pixels, -2048..2047), z, 1/w (1: no
 * perspective here), and the shader's three varyings: the tag / 255, then two unused. */
static inline void uvm2_v3d_pack(uint32_t *p, float x, float y, float z, float tag_over_255)
{
    union { float f; uint32_t u; } a, b, c;
    a.f = z, b.f = 1.0f, c.f = tag_over_255;
    p[0] = ((uint32_t)(int32_t)(y * 16.0f) << 16) | ((uint32_t)(int32_t)(x * 16.0f) & 0xFFFFu);
    p[1] = a.u;
    p[2] = b.u;
    p[3] = c.u;
    p[4] = 0;
    p[5] = 0;
}

/* What the last frame cost, in microseconds of the ARM's clock: building the lists,
 * binning, rendering, and making the result visible to the ARM. */
typedef struct { uint32_t build_us, bin_us, render_us, sync_us; } uvm2_v3d_times;
const uvm2_v3d_times *uvm2_v3d_last_times(void);

/* The last thing that went wrong (or what init found), as one line. */
const char *uvm2_v3d_report(void);

#ifdef __cplusplus
}
#endif
#endif
