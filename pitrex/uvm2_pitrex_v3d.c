/* uvm2_pitrex_v3d.c -- see uvm2_pitrex_v3d.h. Packet layouts: AG100 section 9 and the
 * Linux driver's vc4_packet.h; register offsets: vc4_regs.h. The unit is driven the way a
 * bare-metal program can be sure of: bin, wait for the binner's flush, render, wait for the
 * frame -- no semaphores, no interrupts. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "uvm2_pitrex_v3d.h"

uint32_t uvm2_now_us(void);	/* the 1 MHz system timer (uvm2_bus_pitrex.c) */
uint32_t lib_bcm2835_mailbox_write_read(uint8_t channel, uint32_t data);	/* baremetal pi_support.c */

/* ---- the unit's registers (bus 0x7EC00000) ---- */
#define V3D_BASE 0x3FC00000u
#define V3D(off) (*(volatile uint32_t *)(uintptr_t)(V3D_BASE + (off)))
enum {
	IDENT0 = 0x000, IDENT1 = 0x004, IDENT2 = 0x008,
	L2CACTL = 0x020, SLCACTL = 0x024, INTCTL = 0x030,
	CT0CS = 0x100, CT1CS = 0x104, CT0EA = 0x108, CT1EA = 0x10C, CT0CA = 0x110, CT1CA = 0x114,
	PCS = 0x130, BFC = 0x134, RFC = 0x138,
	BPOA = 0x308, BPOS = 0x30C,
	DBGE = 0xF00, ERRSTAT = 0xF20,
};
#define IDENT0_V3D 0x02443356u	/* 'V' '3' 'D', version 2 */

/* The unit reads and writes RAM through the alias that skips the GPU's L2 (the ARM cannot
 * see that cache on this chip, so anything through it would be stale for us). */
#define BUS(p) ( 0xC0000000u | (uint32_t)(uintptr_t)(p) )

/* ---- this program's RAM for the unit ----
 * Sizes: the binner's tile allocation grows in blocks per tile as triangles land in it (the
 * Linux driver gives it 512 KB and 512 KB more on overflow); the tile state is 48 bytes a
 * tile. All of it must share the top four address bits (28-bit pointers): it is one static
 * block, far below 256 MB. Every buffer starts and ends on a cache line, so cleaning or
 * invalidating one never touches its neighbours. */
#define LINE 64u
#define TILES_X ( ( UVM2_V3D_MAX_W + 63 ) / 64 )
#define TILES_Y ( ( UVM2_V3D_MAX_H + 63 ) / 64 )
#define TILE_ALLOC_BYTES ( 512u * 1024u )
#define TILE_OVERFLOW_BYTES ( 512u * 1024u )
#define VERT_WORDS UVM2_V3D_VERT_WORDS	/* packed x y (12.4), z, 1/w, and the shader's three varyings */
#define BIN_CL_BYTES ( 256u + 14u * ( UVM2_V3D_MAX_TRIS * 3u / 65535u + 2u ) )
#define RENDER_CL_BYTES ( 64u + 16u * TILES_X * TILES_Y )

typedef struct {
	/* tile state first, rounded to 4 KB, and the tile allocation after it on a 4 KB boundary:
	 * the layout the Linux driver gives the binner (vc4_validate.c) */
	uint8_t tile_state[ ( 48u * TILES_X * TILES_Y + 4095u ) / 4096u * 4096u ];
	uint8_t tile_alloc[ TILE_ALLOC_BYTES ];
	uint8_t tile_overflow[ TILE_OVERFLOW_BYTES ];
	uint32_t colour[ TILES_X * 64 * TILES_Y * 64 ];
	uint32_t verts[ UVM2_V3D_MAX_VERTS * VERT_WORDS ];
	uint16_t idx[ ( UVM2_V3D_MAX_TRIS * 3 + 31 ) / 32 * 32 ];
	uint8_t bin_cl[ ( BIN_CL_BYTES + LINE - 1 ) / LINE * LINE ];
	uint8_t render_cl[ ( RENDER_CL_BYTES + LINE - 1 ) / LINE * LINE ];
	uint8_t shader_rec[ LINE ];	/* 16 bytes used */
	uint32_t fs[ LINE / 2 ];		/* 32 words */
	uint32_t uniforms[ LINE / 4 ];	/* none read; an address for the record */
} v3d_mem;
#ifdef UVM2_V3D_MEM_ADDR
/* UVM2_V3D_MEM_ADDR: the block at an address the program owns (4 KB aligned, below 256 MB), not
 * in its image: a program whose memory below some line is spoken for (MGS: its heap must end
 * below 16 MB) puts the unit's ~3 MB past it. uvm2_v3d_init clears it. */
_Static_assert( ( UVM2_V3D_MEM_ADDR & 4095u ) == 0, "UVM2_V3D_MEM_ADDR must be 4 KB aligned" );
#define s_mem ( *(v3d_mem *)(uintptr_t)( UVM2_V3D_MEM_ADDR ) )
#else
static v3d_mem s_mem __attribute__(( aligned( 4096 ) ));
#endif

static int s_ok;
static int s_stride;
static uvm2_v3d_times s_times;
static char s_report[ 320 ];

const uvm2_v3d_times *uvm2_v3d_last_times( void ) { return &s_times; }
const char *uvm2_v3d_report( void ) { return s_report; }
int uvm2_v3d_stride( void ) { return s_stride; }

/* ---- the ARM's cache over a buffer the unit reads (clean) or writes (invalidate) ---- */
static void cache_clean( const void *p, uint32_t n )
{
	for ( uintptr_t a = (uintptr_t)p & ~(uintptr_t)( LINE - 1 ); a < (uintptr_t)p + n; a += LINE )
		__asm__ volatile( "mcr p15, 0, %0, c7, c10, 1" :: "r"( a ) : "memory" );	/* DCCMVAC */
	__asm__ volatile( "dsb" ::: "memory" );
}
static void cache_clean_inval( const void *p, uint32_t n )
{
	for ( uintptr_t a = (uintptr_t)p & ~(uintptr_t)( LINE - 1 ); a < (uintptr_t)p + n; a += LINE )
		__asm__ volatile( "mcr p15, 0, %0, c7, c14, 1" :: "r"( a ) : "memory" );	/* DCCIMVAC */
	__asm__ volatile( "dsb" ::: "memory" );
}
static void cache_inval( const void *p, uint32_t n )	/* (p and n whole lines: see s_mem) */
{
	for ( uintptr_t a = (uintptr_t)p; a < (uintptr_t)p + n; a += LINE )
		__asm__ volatile( "mcr p15, 0, %0, c7, c6, 1" :: "r"( a ) : "memory" );	/* DCIMVAC */
	__asm__ volatile( "dsb" ::: "memory" );
}

/* ---- the firmware: power the unit on (property tag 0x30012, "enable QPU") ----
 * In the baremetal tree's coherent page, as its own property calls are (pi_support.c). */
#define MEM_COHERENT_REGION 0x3e00000u
static int property1( uint32_t tag, uint32_t a, uint32_t b, int nargs, uint32_t *out )
{
	volatile uint32_t *m = (volatile uint32_t *)(uintptr_t)MEM_COHERENT_REGION;
	m[ 0 ] = 8 * 4;		/* size */
	m[ 1 ] = 0;			/* request */
	m[ 2 ] = tag;
	m[ 3 ] = 8;			/* value buffer */
	m[ 4 ] = (uint32_t)nargs * 4u;	/* request length */
	m[ 5 ] = a;
	m[ 6 ] = b;
	m[ 7 ] = 0;			/* end */
	__asm__ volatile( "dsb" ::: "memory" );
	(void)lib_bcm2835_mailbox_write_read( 8, MEM_COHERENT_REGION );
	if ( out )
		*out = m[ 5 ];
	return m[ 1 ] == 0x80000000u ? 0 : -1;
}

/* "enable QPU" (0x30012): what user programs ask; the firmware counts it. (Its "set domain
 * state" 0x38030 for domain 10 answers OK and changes nothing for a hung unit.) */
static int qpu_enable( uint32_t on )
{
	uint32_t r = 0;
	return property1( 0x00030012u, on, 0, 1, &r ) ? -1 : (int)r;
}

/* ---- packets: bytes, little-endian, unaligned (the lists are byte streams) ---- */
static uint8_t *put8( uint8_t *p, uint32_t v ) { *p++ = (uint8_t)v; return p; }
static uint8_t *put16( uint8_t *p, uint32_t v ) { p = put8( p, v ); return put8( p, v >> 8 ); }
static uint8_t *put32( uint8_t *p, uint32_t v ) { p = put16( p, v ); return put16( p, v >> 16 ); }

/* The fragment shader: LdB-ECM's (github.com/LdB-ECM/Raspberry-Pi, GLES2_Rotate/rpi-GLES.c,
 * which draws frame after frame on bare metal), changed to write the fragment's Z (register
 * file B 15) to the depth buffer after its scoreboard wait, and to the colour buffer the
 * same Z in the low 24 bits with varying 0 (the triangle's tag / 255) packed into the top
 * byte by the multiplier's 8d pack -- depth and "which object" in one word.
 * Varyings 1 and 2 are read and thrown away. Our first shader, without varyings and without
 * the explicit wait, drew one or two frames after power-on and then hung every QPU on its
 * first tile-buffer write until the power went: bisected from LdB's lists to ours a step at
 * a time, it was the shader alone (2026-12-09). Which of the two it needs is not known yet.
 * Words low then high; the new ones built field by field from LdB's (AG100 section 3). */
static const uint32_t k_fs[ 20 ] = {
	0x958e0dbfu, 0xd1724823u,	/* mov r0, vary; mov r3.8d, 1.0 */
	0x818e7176u, 0x40024821u,	/* fadd r0, r0, r5; mov r1, vary; sbwait */
	0x159CFFC0u, 0x10020B27u,	/* or tlb_z, rb15, rb15 */
	0x818e7376u, 0x10024862u,	/* fadd r1, r1, r5; mov r2, vary */
	0x019e7540u, 0x100208A7u,	/* fadd r2, r2, r5; nop */
	0x159CFFC0u, 0x100208E7u,	/* or r3, rb15, rb15; nop */
	0x809e7000u, 0x117049e3u,	/* nop; mov r3.8d, r0 */
	0x159e76c0u, 0x30020ba7u,	/* mov tlbc, r3; nop; thrend */
	0x009e7000u, 0x100009e7u,	/* nop */
	0x009e7000u, 0x500009e7u,	/* nop; sbdone */
};

static void say_regs( const char *what )
{
	snprintf( s_report, sizeof s_report,
		"v3d: %s: CT0CS %08lx CA %08lx CT1CS %08lx CA %08lx RA0 %08lx PC %08lx LC %08lx PCS %08lx ERRSTAT %08lx DBGE %08lx FDBG %08lx %08lx %08lx %08lx",
		what, (unsigned long)V3D( CT0CS ), (unsigned long)V3D( CT0CA ), (unsigned long)V3D( CT1CS ),
		(unsigned long)V3D( CT1CA ), (unsigned long)V3D( 0x11C ), (unsigned long)V3D( 0x12C ), (unsigned long)V3D( 0x124 ),
		(unsigned long)V3D( PCS ), (unsigned long)V3D( ERRSTAT ), (unsigned long)V3D( DBGE ),
		(unsigned long)V3D( 0xF04 ), (unsigned long)V3D( 0xF08 ), (unsigned long)V3D( 0xF0C ), (unsigned long)V3D( 0xF10 ) );
}

/* Bring-up: n bytes at a bus address the unit wrote (its alias stripped), as hex; and the
 * binner's pool pointer after the last binning. */
uint32_t uvm2_v3d_bpca, uvm2_v3d_bpcs;
int uvm2_v3d_dump_bus( uint32_t bus, int bytes, char *out, int n )
{
	const uint8_t *p = (const uint8_t *)(uintptr_t)( bus & 0x3FFFFFFFu );
	cache_inval( (const void *)( (uintptr_t)p & ~(uintptr_t)( LINE - 1 ) ), (uint32_t)( bytes + 2 * LINE ) & ~( LINE - 1 ) );
	int k = 0;
	for ( int i = 0; i < bytes && k + 3 < n; i++ )
		k += snprintf( out + k, (size_t)( n - k ), "%02x", p[ i ] );
	return k;
}
uint32_t uvm2_v3d_tile_bus( int tile ) { return BUS( s_mem.tile_alloc + tile * 32 ); }

/* Bring-up: the unit's own performance counters (AG100 table 82), one source each, and the
 * scheduler and VPM registers -- to see what a frame used up. */
static const uint8_t k_count_src[16] = { 1, 0, 2, 3, 5, 6, 9, 13, 15, 16, 18, 19, 20, 21, 28, 29 };
static void counters_start( void )
{
	for ( int i = 0; i < 16; i++ )
		V3D( 0x684 + i * 8 ) = k_count_src[ i ];
	V3D( 0x670 ) = 0xFFFFu;		/* clear */
	V3D( 0x674 ) = 0x8000FFFFu;	/* enable: the sixteen, and bit 31 the AG100 calls reserved and
					 * without which nothing counts (vc4_regs.h V3D_PCTRE_EN) */
}
int uvm2_v3d_counters( char *out, int n )
{
	int k = snprintf( out, (size_t)n, "SQRSV %08lx %08lx SQCNTL %lx SRQCS %08lx VPACNTL %lx VPMBASE %lx; counts",
		(unsigned long)V3D( 0x410 ), (unsigned long)V3D( 0x414 ), (unsigned long)V3D( 0x418 ),
		(unsigned long)V3D( 0x43C ), (unsigned long)V3D( 0x500 ), (unsigned long)V3D( 0x504 ) );
	for ( int i = 0; i < 16 && k + 16 < n; i++ )
		k += snprintf( out + k, (size_t)( n - k ), " %u:%lu", k_count_src[ i ], (unsigned long)V3D( 0x680 + i * 8 ) );
	return k;
}

/* Bring-up: the first 8 bytes of each of the first `tiles` tile lists, as hex. */
int uvm2_v3d_dump_tiles( int tiles, char *out, int n )
{
	cache_inval( s_mem.tile_alloc, 4096 );
	int k = 0;
	for ( int t = 0; t < tiles && k + 20 < n; t++ )
	{
		const uint8_t *p = s_mem.tile_alloc + t * 32;
		for ( int i = 0; i < 8; i++ )
			k += snprintf( out + k, (size_t)( n - k ), "%02x", p[ i ] );
		out[ k++ ] = ' ';
		out[ k ] = 0;
	}
	return k;
}

static void reset_threads( void )
{
	V3D( CT0CS ) = 0x8000;
	V3D( CT1CS ) = 0x8000;
	V3D( BFC ) = 1;
	V3D( RFC ) = 1;
	V3D( INTCTL ) = 0xF;
}

/* The unit's own reset, as Linux does it (drivers/pmdomain/bcm/bcm2835-power.c,
 * bcm2835_reset_reset -> asb_power_off/on): stop its two AXI bridges, hold V3DRSTN in the
 * power manager's GRAFX register low, let go, start the bridges. Registers: PM at 0x7E100000,
 * the async bridges at 0x7E00A000 (the device tree's "raspberrypi,bcm2835-power" reg). */
#define PM_GRAFX	( *(volatile uint32_t *)0x3F10010Cu )
#define ASB_V3D_S	( *(volatile uint32_t *)0x3F00A008u )
#define ASB_V3D_M	( *(volatile uint32_t *)0x3F00A00Cu )
#define PM_PASSWORD	0x5A000000u
#define PM_V3DRSTN	( 1u << 6 )
#define ASB_REQ_STOP	1u
#define ASB_ACK		2u
static uint32_t s_reset_note;	/* bit 0: the slave bridge did not stop, bit 1: the master; 2, 3: did not start */

static int asb_set( volatile uint32_t *reg, int run )
{
	const uint32_t v = run ? ( *reg & ~ASB_REQ_STOP ) : ( *reg | ASB_REQ_STOP );
	*reg = PM_PASSWORD | ( v & 0x00FFFFFFu );
	const uint32_t t = uvm2_now_us();
	while ( uvm2_now_us() - t < 100u )
		if ( !!( *reg & ASB_ACK ) != run )
			return 0;
	return -1;
}

static void setup_regs( void )
{
	reset_threads();
	V3D( BPOA ) = 0;	/* no overflow memory until the binner asks (vc4_v3d.c) */
	V3D( BPOS ) = 0;
	/* The firmware leaves 4 KB of the 12 KB VPM reserved for user programs (VPMBASE 0x10,
	 * read 2026-12-09); the Linux driver gives it all to shading (vc4_v3d.c). */
	V3D( 0x504 ) = 0;
	counters_start();
}

/* V3DRSTN clears the control lists and the counters but leaves stuck QPUs stuck (16 hung
 * frames of 16 after it, 2026-12-09). Turning the whole GRAFX domain off as Linux's
 * bcm2835_power_power_off does is worse: it never says POWOK again, not even through the
 * firmware's off/on, until the console's power goes. So: this reset, and power for a hang. */
static void spin_us( uint32_t us ) { const uint32_t t = uvm2_now_us(); while ( uvm2_now_us() - t < us ) { } }
static void power_cycle( void )
{
	s_reset_note = 0;
	if ( asb_set( &ASB_V3D_S, 0 ) ) s_reset_note |= 1;
	if ( asb_set( &ASB_V3D_M, 0 ) ) s_reset_note |= 2;
	PM_GRAFX = PM_PASSWORD | ( PM_GRAFX & 0x00FFFFFFu & ~PM_V3DRSTN );
	spin_us( 10 );	/* 32 clocks */
	PM_GRAFX = PM_PASSWORD | ( ( PM_GRAFX & 0x00FFFFFFu ) | PM_V3DRSTN );
	if ( asb_set( &ASB_V3D_M, 1 ) ) s_reset_note |= 4;
	if ( asb_set( &ASB_V3D_S, 1 ) ) s_reset_note |= 8;
	if ( ( PM_GRAFX & 2u ) == 0 )	/* POWOK gone: the unit is off, its registers would hang the bus */
		s_reset_note |= 0x10, s_ok = 0;
	else
		setup_regs();
}
uint32_t uvm2_v3d_reset_note( void ) { return s_reset_note | ( PM_GRAFX & 0xFFFFu ) << 16; }

int uvm2_v3d_init( void )
{
	s_ok = 0;
#ifdef UVM2_V3D_MEM_ADDR
	memset( &s_mem, 0, sizeof s_mem );	/* (not .bss: nobody cleared it) */
#endif
	/* The unit keeps its state across programs (the reset button restarts the ARM's
	 * program, not the Pi): its control lists are reset here; QPUs an earlier program hung
	 * stay hung until the console's power goes (see power_cycle). */
	const int on = qpu_enable( 1 );
	const uint32_t cs0 = V3D( CT1CS ), ca0 = V3D( CT1CA );
	const uint32_t grafx0 = PM_GRAFX;
	power_cycle();
	if ( s_reset_note & 0x10 )
	{
		snprintf( s_report, sizeof s_report, "v3d: GRAFX did not power back on (PM_GRAFX %lx -> %lx, note %lx)",
			(unsigned long)grafx0, (unsigned long)PM_GRAFX, (unsigned long)s_reset_note );
		return -3;
	}
	const int dom_off = (int)s_reset_note, dom_on = (int)( grafx0 & 0xFFFFu );
	const uint32_t cs1 = V3D( CT1CS ), ca1 = V3D( CT1CA );
	if ( on < 0 )
	{
		snprintf( s_report, sizeof s_report, "v3d: the firmware did not take the power-on request" );
		return -1;
	}
	const uint32_t id0 = V3D( IDENT0 ), id1 = V3D( IDENT1 ), id2 = V3D( IDENT2 );
	if ( id0 != IDENT0_V3D )
	{
		snprintf( s_report, sizeof s_report, "v3d: IDENT0 %08lx, not V3D (power-on said %d)",
			(unsigned long)id0, on );
		return -2;
	}
	/* IDENT1: revision 3:0, NSLC 7:4, QUPS 11:8, TUPS 15:12, NSEM 23:16, HDRT 27:24, VPMSZ 31:28 */
	snprintf( s_report, sizeof s_report,
		"v3d: alive, IDENT0 %08lx IDENT1 %08lx (rev %lu, %lu slices x %lu QPUs, VPM %lu KB) IDENT2 %08lx;"
		" reset note %x, PM_GRAFX before %x: CT1CS %08lx CA %08lx -> %08lx %08lx",
		(unsigned long)id0, (unsigned long)id1, (unsigned long)( id1 & 15 ), (unsigned long)( ( id1 >> 4 ) & 15 ),
		(unsigned long)( ( id1 >> 8 ) & 15 ), (unsigned long)( ( id1 >> 28 ) ? ( id1 >> 28 ) : 16 ),
		(unsigned long)id2, dom_off, dom_on, (unsigned long)cs0, (unsigned long)ca0, (unsigned long)cs1,
		(unsigned long)ca1 );
	/* The shader and its record never change. The rest of the block is the unit's alone: its
	 * lines in the ARM's cache (from zeroing the program's bss) must be gone before the unit
	 * writes there, or an eviction later would write them over its work. */
	memcpy( s_mem.fs, k_fs, sizeof k_fs );
	uint8_t *r = s_mem.shader_rec;
	r = put8( r, 0x01 );			/* fragment shader single-threaded; no clip header, no point size */
	r = put8( r, VERT_WORDS * 4 );	/* stride */
	r = put8( r, 0xcc );			/* uniforms (not used: LdB's value) */
	r = put8( r, 3 );				/* varyings */
	r = put32( r, BUS( s_mem.fs ) );
	r = put32( r, BUS( s_mem.uniforms ) );
	r = put32( r, BUS( s_mem.verts ) );
	cache_clean_inval( &s_mem, sizeof s_mem );
	s_ok = 1;
	return 0;
}

/* Waits for a counter (BFC or RFC) to move; 0 if it did within the time. */
static int wait_count( uint32_t reg, uint32_t limit_us )
{
	const uint32_t t0 = uvm2_now_us();
	while ( ( V3D( reg ) & 0xFF ) == 0 )
		if ( uvm2_now_us() - t0 > limit_us )
			return -1;
	V3D( reg ) = 1;
	return 0;
}

const uint32_t *uvm2_v3d_frame( int w, int h, const uvm2_v3d_vert *v, int nv,
                                const uint16_t *idx, int nt )
{
	if ( !s_ok )
		return 0;
	if ( nv > UVM2_V3D_MAX_VERTS || nt > UVM2_V3D_MAX_TRIS || nv < 0 || nt < 0 )
	{
		snprintf( s_report, sizeof s_report, "v3d: %d vertices, %d triangles do not fit", nv, nt );
		return 0;
	}
	const uint32_t t0 = uvm2_now_us();
	uint32_t *pv = s_mem.verts;
	for ( int i = 0; i < nv; i++, pv += VERT_WORDS )
		uvm2_v3d_pack( pv, v[ i ].x, v[ i ].y, v[ i ].z, (float)( v[ i ].tag & 255u ) * ( 1.0f / 255.0f ) );
	memcpy( s_mem.idx, idx, (size_t)nt * 3u * sizeof( uint16_t ) );
	const uint32_t t_conv = uvm2_now_us() - t0;
	const uint32_t *out = uvm2_v3d_frame_packed( w, h, nv, nt );
	s_times.build_us += t_conv;
	return out;
}

uint32_t *uvm2_v3d_vertex_memory( int *max_verts )
{
	if ( max_verts ) *max_verts = UVM2_V3D_MAX_VERTS;
	return s_mem.verts;
}
uint16_t *uvm2_v3d_index_memory( int *max_tris )
{
	if ( max_tris ) *max_tris = UVM2_V3D_MAX_TRIS;
	return s_mem.idx;
}

const uint32_t *uvm2_v3d_frame_packed( int w, int h, int nv, int nt )
{
	if ( !s_ok )
		return 0;
	if ( w <= 0 || h <= 0 || w > UVM2_V3D_MAX_W || h > UVM2_V3D_MAX_H || nv > UVM2_V3D_MAX_VERTS ||
		nt > UVM2_V3D_MAX_TRIS || nv < 0 || nt < 0 )
	{
		snprintf( s_report, sizeof s_report, "v3d: frame %dx%d with %d vertices, %d triangles does not fit", w, h, nv, nt );
		return 0;
	}
	const uint32_t t0 = uvm2_now_us();
	const int tx = ( w + 63 ) / 64, ty = ( h + 63 ) / 64;
	s_stride = w;

	/* the binning list */
	uint8_t *b = s_mem.bin_cl;
	b = put8( b, 0x70 );	/* tile binning mode */
	b = put32( b, BUS( s_mem.tile_alloc ) );
	b = put32( b, TILE_ALLOC_BYTES );
	b = put32( b, BUS( s_mem.tile_state ) );
	b = put8( b, (uint32_t)tx );
	b = put8( b, (uint32_t)ty );
	b = put8( b, 0x04 | ( 2u << 5 ) );	/* auto-initialise the tile state; first block 32 bytes, then 128 */
	b = put8( b, 0x06 );	/* start tile binning */
	/* Primitive list format (a rendering packet): 0x32 as hackdriver and LdB send it. The
	 * binner writes its own (0x12) into the tile lists whatever this says (read back,
	 * 2026-12-09). */
	b = put8( b, 0x38 );
	b = put8( b, 0x32 );
	b = put8( b, 0x66 );	/* clip window */
	b = put16( b, 0 ); b = put16( b, 0 ); b = put16( b, (uint32_t)w ); b = put16( b, (uint32_t)h );
	b = put8( b, 0x60 );	/* configuration: both faces; depth less-than, written; early-Z updates (as the examples) */
	b = put8( b, 0x03 ); b = put8( b, 0x90 ); b = put8( b, 0x02 );
	b = put8( b, 0x67 );	/* viewport offset 0, 0 */
	b = put16( b, 0 ); b = put16( b, 0 );
	b = put8( b, 0x41 );	/* NV shader state */
	b = put32( b, BUS( s_mem.shader_rec ) );
	if ( nt > 0 )
	{
		b = put8( b, 0x20 );	/* indexed primitive list: 16-bit, triangles */
		b = put8( b, 0x14 );
		b = put32( b, (uint32_t)nt * 3u );
		b = put32( b, BUS( s_mem.idx ) );
		b = put32( b, nv > 0 ? (uint32_t)nv - 1u : 0u );
	}
	b = put8( b, 0x04 );	/* flush: caps every tile list with a return (as Mesa and PeterLemon) */
	const uint32_t bin_end = BUS( b );

	/* the rendering list: clear to far, then each tile: its coordinates, its primitives, a store */
	uint8_t *r = s_mem.render_cl;
	r = put8( r, 0x72 );	/* clear colours: colour = depth = far */
	r = put32( r, 0x00FFFFFFu ); r = put32( r, 0x00FFFFFFu );
	r = put32( r, 0x00FFFFFFu );	/* clear Z 23:0, VG mask 31:24 */
	r = put8( r, 0 );				/* clear stencil */
	/* The store of nothing before the rendering mode, as the Linux driver orders it
	 * (vc4_render_cl.c). (PeterLemon and LdB put the mode first; either works.) */
	r = put8( r, 0x73 ); r = put8( r, 0 ); r = put8( r, 0 );	/* the first tile... */
	r = put8( r, 0x1C ); r = put16( r, 0 ); r = put32( r, 0 );	/* ...stored as nothing: the clears take */
	r = put8( r, 0x71 );	/* tile rendering mode: raster RGBA8888; early Z on, less-than direction */
	r = put32( r, BUS( s_mem.colour ) );
	r = put16( r, (uint32_t)w ); r = put16( r, (uint32_t)h );
	r = put16( r, 1u << 2 );
	for ( int y = 0; y < ty; y++ )
		for ( int x = 0; x < tx; x++ )
		{
			r = put8( r, 0x73 ); r = put8( r, (uint32_t)x ); r = put8( r, (uint32_t)y );
			r = put8( r, 0x11 );	/* branch to the tile's primitives (first blocks are 32 bytes) */
			r = put32( r, BUS( s_mem.tile_alloc + ( y * tx + x ) * 32 ) );
			r = put8( r, ( x == tx - 1 && y == ty - 1 ) ? 0x19 : 0x18 );	/* store colour; the last ends the frame */
		}
	const uint32_t render_end = BUS( r );

	/* the tile state zeroed every job, auto-initialised or not (vc4_validate.c: "otherwise
	 * the PTB might consume a stale tile state") */
	memset( s_mem.tile_state, 0, sizeof s_mem.tile_state );
	cache_clean( s_mem.tile_state, sizeof s_mem.tile_state );
	cache_clean( s_mem.verts, (uint32_t)nv * VERT_WORDS * 4u );
	cache_clean( s_mem.idx, (uint32_t)nt * 6u );
	cache_clean( s_mem.bin_cl, (uint32_t)( b - s_mem.bin_cl ) );
	cache_clean( s_mem.render_cl, (uint32_t)( r - s_mem.render_cl ) );
	const uint32_t t1 = uvm2_now_us();

	/* bin */
	V3D( L2CACTL ) = 4;				/* the unit's caches, every job (the Linux driver) */
	V3D( SLCACTL ) = 0x0F0F0F0Fu;
	V3D( BFC ) = 1;
	V3D( RFC ) = 1;
	V3D( INTCTL ) = 0xFu;			/* every flag an earlier job left (the driver acks them) */
	V3D( CT0CA ) = BUS( s_mem.bin_cl );
	V3D( CT0EA ) = bin_end;			/* (writing the end starts it) */
	/* The overflow memory only when the binner asks for it (INTCTL OUTOMEM), as the Linux
	 * driver does (vc4_irq.c); it stops dead until it gets some. */
	{
		const uint32_t tb = uvm2_now_us();
		int given = 0;
		while ( ( V3D( BFC ) & 0xFF ) == 0 && uvm2_now_us() - tb < 200000u )
			if ( ( V3D( INTCTL ) & 4 ) && !given )
			{
				V3D( BPOA ) = BUS( s_mem.tile_overflow );
				V3D( BPOS ) = TILE_OVERFLOW_BYTES;
				V3D( INTCTL ) = 4;
				given = 1;
			}
	}
	if ( wait_count( BFC, 1000u ) )
	{
		say_regs( "binning did not finish" );
		power_cycle();
		return 0;
	}
	uvm2_v3d_bpca = V3D( 0x300 );
	uvm2_v3d_bpcs = V3D( 0x304 );
	const uint32_t t2 = uvm2_now_us();

	/* render */
	V3D( CT1CA ) = BUS( s_mem.render_cl );
	V3D( CT1EA ) = render_end;
	if ( wait_count( RFC, 200000u ) )
	{
		say_regs( "rendering did not finish" );
		power_cycle();
		return 0;
	}
	const uint32_t t3 = uvm2_now_us();
	const uint32_t bytes = (uint32_t)( w * h ) * 4u;
	cache_inval( s_mem.colour, ( bytes + LINE - 1 ) / LINE * LINE );
	const uint32_t t4 = uvm2_now_us();
	s_times.build_us = t1 - t0;
	s_times.bin_us = t2 - t1;
	s_times.render_us = t3 - t2;
	s_times.sync_us = t4 - t3;
	return s_mem.colour;
}
