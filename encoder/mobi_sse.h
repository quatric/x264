/*****************************************************************************
 * mobi_sse.h: SSE2 stand-ins for the NEON intrinsics the Mobiclip kernels use
 *****************************************************************************
 * Copyright (C) 2026 quatric <quatricsoftware@gmail.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *****************************************************************************/

#ifndef X264_ENCODER_MOBI_SSE_H
#define X264_ENCODER_MOBI_SSE_H

/* The Mobiclip kernels are written against a handful of NEON intrinsics.  On
 * x86-64 each of those is given a baseline-SSE2 definition of the same name
 * and the same arithmetic, so the one set of kernels builds for both and no
 * CPU detection is needed (SSE2 is part of x86-64).
 *
 * Conventions:
 *  - every vector type is an __m128i;
 *  - the 64-bit vectors (int16x4_t, uint8x8_t, uint32x2_t) sit in the low half
 *    of a register and nothing here ever looks at the upper half;
 *  - shifts by a vector (vshl*) take one count for all lanes, which is how the
 *    kernels use them;
 *  - vmaxvq_u16/u32 return 0 or 1, and are only ever tested for non-zero. */

#include <emmintrin.h>
#include <stdint.h>

typedef __m128i int16x4_t;
typedef __m128i int16x8_t;
typedef __m128i int32x4_t;
typedef __m128i uint16x4_t;
typedef __m128i uint16x8_t;
typedef __m128i uint8x8_t;
typedef __m128i uint8x16_t;
typedef __m128i uint32x2_t;
typedef struct { __m128i val[2]; } uint8x16x2_t;
typedef struct { __m128i val[4]; } uint8x16x4_t;

#define MOBI_ZERO _mm_setzero_si128()

/* ---- loads, stores, constants -------------------------------------------- */
#define vld1q_s16( p ) _mm_loadu_si128( (const __m128i*)(p) )
#define vld1q_u16( p ) _mm_loadu_si128( (const __m128i*)(p) )
#define vld1q_u8( p )  _mm_loadu_si128( (const __m128i*)(p) )
#define vld1_s16( p )  _mm_loadl_epi64( (const __m128i*)(p) )
#define vld1_u16( p )  _mm_loadl_epi64( (const __m128i*)(p) )
#define vld1_u8( p )   _mm_loadl_epi64( (const __m128i*)(p) )
#define vst1q_s16( p, v ) _mm_storeu_si128( (__m128i*)(p), (v) )
#define vst1q_u8( p, v )  _mm_storeu_si128( (__m128i*)(p), (v) )
#define vst1_s16( p, v )  _mm_storel_epi64( (__m128i*)(p), (v) )
#define vst1_u8( p, v )   _mm_storel_epi64( (__m128i*)(p), (v) )

#define vdup_n_s16( x )  _mm_set1_epi16( (short)(x) )
#define vdupq_n_s16( x ) _mm_set1_epi16( (short)(x) )
#define vdupq_n_s32( x ) _mm_set1_epi32( (int)(x) )
#define vdup_n_u32( x )  _mm_set1_epi32( (int)(x) )

/* lane 0 or 1 of a 32-bit pair */
static ALWAYS_INLINE __m128i vset_lane_u32( uint32_t v, __m128i a, int lane )
{
    return lane ? _mm_unpacklo_epi32( a, _mm_cvtsi32_si128( (int)v ) )
                : _mm_unpacklo_epi32( _mm_cvtsi32_si128( (int)v ), _mm_srli_si128( a, 4 ) );
}
#define vsetq_lane_s16( v, a, n ) _mm_insert_epi16( (a), (v), (n) )
/* lane 0 only, which is all the kernels set */
#define vsetq_lane_s32( v, a, n ) \
    ( (void)sizeof( char[(n) == 0 ? 1 : -1] ), \
      _mm_castps_si128( _mm_move_ss( _mm_castsi128_ps( a ), _mm_castsi128_ps( _mm_cvtsi32_si128( (int)(v) ) ) ) ) )
#define vget_lane_u32( a, n ) ((uint32_t)_mm_cvtsi128_si32( _mm_srli_si128( (a), 4*(n) ) ))

/* ---- reinterpret: all one type ------------------------------------------- */
#define vreinterpret_s16_s32( a )   (a)
#define vreinterpret_s32_s16( a )   (a)
#define vreinterpret_u32_u8( a )    (a)
#define vreinterpret_u8_u32( a )    (a)
#define vreinterpretq_s16_u16( a )  (a)
#define vreinterpretq_u16_s16( a )  (a)
#define vreinterpretq_s32_u32( a )  (a)
#define vreinterpretq_u32_s32( a )  (a)
#define vreinterpretq_u8_s16( a )   (a)
#define vreinterpretq_u16_u8( a )   (a)

/* ---- halves -------------------------------------------------------------- */
#define vget_low_s16( a )  (a)
#define vget_low_u16( a )  (a)
#define vget_low_u8( a )   (a)
#define vget_high_s16( a ) _mm_srli_si128( (a), 8 )
#define vget_high_u16( a ) _mm_srli_si128( (a), 8 )
#define vcombine_s16( lo, hi ) _mm_unpacklo_epi64( (lo), (hi) )
#define vcombine_u8( lo, hi )  _mm_unpacklo_epi64( (lo), (hi) )

/* ---- integer arithmetic -------------------------------------------------- */
#define vadd_s16( a, b )  _mm_add_epi16( a, b )
#define vaddq_s16( a, b ) _mm_add_epi16( a, b )
#define vsub_s16( a, b )  _mm_sub_epi16( a, b )
#define vsubq_s16( a, b ) _mm_sub_epi16( a, b )
#define vaddq_s32( a, b ) _mm_add_epi32( a, b )
#define vsubq_s32( a, b ) _mm_sub_epi32( a, b )
#define vadd_u8( a, b )   _mm_add_epi8( a, b )
#define vaddq_u8( a, b )  _mm_add_epi8( a, b )
#define vqaddq_s16( a, b ) _mm_adds_epi16( a, b )
#define vmul_s16( a, b )  _mm_mullo_epi16( a, b )
#define vmulq_s16( a, b ) _mm_mullo_epi16( a, b )
#define veorq_s32( a, b ) _mm_xor_si128( a, b )
#define vorrq_s16( a, b ) _mm_or_si128( a, b )
#define vorrq_u16( a, b ) _mm_or_si128( a, b )
#define vorrq_s32( a, b ) _mm_or_si128( a, b )
#define vcgtq_s16( a, b ) _mm_cmpgt_epi16( a, b )
#define vcltq_s16( a, b ) _mm_cmplt_epi16( a, b )

static ALWAYS_INLINE __m128i vtstq_s16( __m128i a, __m128i b )
{
    return _mm_xor_si128( _mm_cmpeq_epi16( _mm_and_si128( a, b ), MOBI_ZERO ), _mm_set1_epi16( -1 ) );
}

static ALWAYS_INLINE __m128i vabsq_s32( __m128i a )
{
    const __m128i s = _mm_srai_epi32( a, 31 );
    return _mm_sub_epi32( _mm_xor_si128( a, s ), s );
}

/* low 32 bits of the 32x32 products */
static ALWAYS_INLINE __m128i mobi_mullo_epi32( __m128i a, __m128i b )
{
    const __m128i e = _mm_mul_epu32( a, b );
    const __m128i o = _mm_mul_epu32( _mm_srli_si128( a, 4 ), _mm_srli_si128( b, 4 ) );
    return _mm_unpacklo_epi32( _mm_shuffle_epi32( e, _MM_SHUFFLE( 0, 0, 2, 0 ) ),
                               _mm_shuffle_epi32( o, _MM_SHUFFLE( 0, 0, 2, 0 ) ) );
}
#define vmlaq_s32( acc, a, b ) _mm_add_epi32( acc, mobi_mullo_epi32( a, b ) )

/* ---- widening ------------------------------------------------------------ */
static ALWAYS_INLINE __m128i mobi_widen_lo_s16( __m128i a ) { return _mm_srai_epi32( _mm_unpacklo_epi16( a, a ), 16 ); }
static ALWAYS_INLINE __m128i mobi_widen_hi_s16( __m128i a ) { return _mm_srai_epi32( _mm_unpackhi_epi16( a, a ), 16 ); }
#define vmovl_s16( a ) mobi_widen_lo_s16( a )
#define vmovl_u16( a ) _mm_unpacklo_epi16( a, MOBI_ZERO )
#define vmovl_u8( a )  _mm_unpacklo_epi8( a, MOBI_ZERO )
#define vaddl_s16( a, b )      _mm_add_epi32( mobi_widen_lo_s16( a ), mobi_widen_lo_s16( b ) )
#define vsubl_s16( a, b )      _mm_sub_epi32( mobi_widen_lo_s16( a ), mobi_widen_lo_s16( b ) )
#define vsubl_high_s16( a, b ) _mm_sub_epi32( mobi_widen_hi_s16( a ), mobi_widen_hi_s16( b ) )
#define vsubl_u8( a, b )       _mm_sub_epi16( _mm_unpacklo_epi8( a, MOBI_ZERO ), _mm_unpacklo_epi8( b, MOBI_ZERO ) )
#define vsubl_high_u8( a, b )  _mm_sub_epi16( _mm_unpackhi_epi8( a, MOBI_ZERO ), _mm_unpackhi_epi8( b, MOBI_ZERO ) )

/* signed 16x16 -> 32 */
#define vmull_s16( a, b )      _mm_unpacklo_epi16( _mm_mullo_epi16( a, b ), _mm_mulhi_epi16( a, b ) )
#define vmull_high_s16( a, b ) _mm_unpackhi_epi16( _mm_mullo_epi16( a, b ), _mm_mulhi_epi16( a, b ) )
#define vmlal_s16( acc, a, b )      _mm_add_epi32( acc, vmull_s16( a, b ) )
#define vmlal_high_s16( acc, a, b ) _mm_add_epi32( acc, vmull_high_s16( a, b ) )

/* ---- narrowing ----------------------------------------------------------- */
/* truncating */
static ALWAYS_INLINE __m128i vmovn_s32( __m128i a )
{
    a = _mm_srai_epi32( _mm_slli_epi32( a, 16 ), 16 );
    return _mm_packs_epi32( a, a );
}
static ALWAYS_INLINE __m128i vmovn_u16( __m128i a )
{
    a = _mm_and_si128( a, _mm_set1_epi16( 0xff ) );
    return _mm_packus_epi16( a, a );
}
/* saturating */
#define vqmovn_s32( a ) _mm_packs_epi32( a, a )
#define vqmovun_s16( a ) _mm_packus_epi16( a, a )

/* ---- shifts -------------------------------------------------------------- */
#define vshl_n_s16( a, n )   _mm_slli_epi16( a, n )
#define vshr_n_s16( a, n )   _mm_srai_epi16( a, n )
#define vshrq_n_s16( a, n )  _mm_srai_epi16( a, n )
#define vshrq_n_s32( a, n )  _mm_srai_epi32( a, n )
#define vshr_n_u8( a, n )    _mm_and_si128( _mm_srli_epi16( a, n ), _mm_set1_epi8( (char)(0xff >> (n)) ) )
#define vshrq_n_u8( a, n )   vshr_n_u8( a, n )

/* One signed count for every lane, taken from lane 0 as NEON takes the low
 * byte of each lane: positive shifts left, negative shifts right
 * (arithmetically). */
static ALWAYS_INLINE __m128i vshlq_s16( __m128i a, __m128i cnt )
{
    const int n = (int8_t)_mm_cvtsi128_si32( cnt );
    return n >= 0 ? _mm_sll_epi16( a, _mm_cvtsi32_si128( n ) ) : _mm_sra_epi16( a, _mm_cvtsi32_si128( -n ) );
}
#define vshl_s16( a, cnt ) vshlq_s16( a, cnt )
static ALWAYS_INLINE __m128i vshlq_s32( __m128i a, __m128i cnt )
{
    const int n = (int8_t)_mm_cvtsi128_si32( cnt );
    return n >= 0 ? _mm_sll_epi32( a, _mm_cvtsi32_si128( n ) ) : _mm_sra_epi32( a, _mm_cvtsi32_si128( -n ) );
}

/* ---- reductions ---------------------------------------------------------- */
static ALWAYS_INLINE int vaddvq_s32( __m128i a )
{
    a = _mm_add_epi32( a, _mm_srli_si128( a, 8 ) );
    a = _mm_add_epi32( a, _mm_srli_si128( a, 4 ) );
    return _mm_cvtsi128_si32( a );
}
#define vmaxvq_u16( a ) (_mm_movemask_epi8( _mm_cmpeq_epi16( a, MOBI_ZERO ) ) != 0xffff)
#define vmaxvq_u32( a ) (_mm_movemask_epi8( _mm_cmpeq_epi32( a, MOBI_ZERO ) ) != 0xffff)

/* ---- table lookups: no byte shuffle before SSSE3, so gather -------------- */
static ALWAYS_INLINE __m128i mobi_tbl( const __m128i *t, int n, __m128i idx )
{
    uint8_t tab[64], ix[16], out[16];
    for( int i = 0; i < n; i++ )
        _mm_storeu_si128( (__m128i*)(tab + 16*i), t[i] );
    _mm_storeu_si128( (__m128i*)ix, idx );
    for( int i = 0; i < 16; i++ )
        out[i] = ix[i] < 16*n ? tab[ix[i]] : 0;
    return _mm_loadu_si128( (const __m128i*)out );
}
#define vqtbl1q_u8( t, idx ) mobi_tbl( &(t), 1, idx )
#define vqtbl2q_u8( t, idx ) mobi_tbl( (t).val, 2, idx )
#define vqtbl4q_u8( t, idx ) mobi_tbl( (t).val, 4, idx )

/* ---- helpers shared with the NEON build, in their SSE2 form -------------- */

static ALWAYS_INLINE void mobi_transpose4_neon( int16x4_t r[4] )
{
    const __m128i a = _mm_unpacklo_epi16( r[0], r[1] );
    const __m128i b = _mm_unpacklo_epi16( r[2], r[3] );
    const __m128i x = _mm_unpacklo_epi32( a, b );
    const __m128i y = _mm_unpackhi_epi32( a, b );
    r[0] = x;
    r[1] = _mm_srli_si128( x, 8 );
    r[2] = y;
    r[3] = _mm_srli_si128( y, 8 );
}

static ALWAYS_INLINE void mobi_transpose4_s32_neon( int32x4_t r[4] )
{
    const __m128i t0 = _mm_unpacklo_epi32( r[0], r[1] ), t1 = _mm_unpacklo_epi32( r[2], r[3] );
    const __m128i t2 = _mm_unpackhi_epi32( r[0], r[1] ), t3 = _mm_unpackhi_epi32( r[2], r[3] );
    r[0] = _mm_unpacklo_epi64( t0, t1 );
    r[1] = _mm_unpackhi_epi64( t0, t1 );
    r[2] = _mm_unpacklo_epi64( t2, t3 );
    r[3] = _mm_unpackhi_epi64( t2, t3 );
}

static ALWAYS_INLINE void mobi_transpose8_neon( int16x8_t r[8] )
{
    const __m128i a0 = _mm_unpacklo_epi16( r[0], r[1] ), a1 = _mm_unpackhi_epi16( r[0], r[1] );
    const __m128i a2 = _mm_unpacklo_epi16( r[2], r[3] ), a3 = _mm_unpackhi_epi16( r[2], r[3] );
    const __m128i a4 = _mm_unpacklo_epi16( r[4], r[5] ), a5 = _mm_unpackhi_epi16( r[4], r[5] );
    const __m128i a6 = _mm_unpacklo_epi16( r[6], r[7] ), a7 = _mm_unpackhi_epi16( r[6], r[7] );
    const __m128i b0 = _mm_unpacklo_epi32( a0, a2 ), b1 = _mm_unpackhi_epi32( a0, a2 );
    const __m128i b2 = _mm_unpacklo_epi32( a1, a3 ), b3 = _mm_unpackhi_epi32( a1, a3 );
    const __m128i b4 = _mm_unpacklo_epi32( a4, a6 ), b5 = _mm_unpackhi_epi32( a4, a6 );
    const __m128i b6 = _mm_unpacklo_epi32( a5, a7 ), b7 = _mm_unpackhi_epi32( a5, a7 );
    r[0] = _mm_unpacklo_epi64( b0, b4 );
    r[1] = _mm_unpackhi_epi64( b0, b4 );
    r[2] = _mm_unpacklo_epi64( b1, b5 );
    r[3] = _mm_unpackhi_epi64( b1, b5 );
    r[4] = _mm_unpacklo_epi64( b2, b6 );
    r[5] = _mm_unpackhi_epi64( b2, b6 );
    r[6] = _mm_unpacklo_epi64( b3, b7 );
    r[7] = _mm_unpackhi_epi64( b3, b7 );
}

/* 8 lanes of sign(c) * ((|c| * mf + offset) >> shift): |c| * mf is formed
 * exactly in 32 bits from the low and high halves of the 16-bit product, and
 * the shift count (negative: right) is the same for every lane.  Gives the
 * low four lanes' results (lo) and the high four's (hi). */
static ALWAYS_INLINE void mobi_quant_sse( __m128i c, __m128i mf, __m128i offset, __m128i neg_shift,
                                          __m128i *lo, __m128i *hi )
{
    const __m128i sgn = _mm_srai_epi16( c, 15 );
    const __m128i mag = _mm_max_epi16( c, _mm_sub_epi16( MOBI_ZERO, c ) );
    const __m128i pl = _mm_mullo_epi16( mag, mf ), ph = _mm_mulhi_epu16( mag, mf );
    const __m128i vl = vshlq_s32( _mm_add_epi32( _mm_unpacklo_epi16( pl, ph ), offset ), neg_shift );
    const __m128i vh = vshlq_s32( _mm_add_epi32( _mm_unpackhi_epi16( pl, ph ), offset ), neg_shift );
    const __m128i sl = _mm_unpacklo_epi16( sgn, sgn ), sh = _mm_unpackhi_epi16( sgn, sgn );
    *lo = _mm_sub_epi32( _mm_xor_si128( vl, sl ), sl );
    *hi = _mm_sub_epi32( _mm_xor_si128( vh, sh ), sh );
}

/* sign(c) * ((|c| * mf + offset) >> shift) in 32 bits, four lanes */
static ALWAYS_INLINE int32x4_t mobi_quant_neon( int16x4_t c, uint16x4_t mf, int32x4_t offset, int32x4_t neg_shift )
{
    __m128i lo, hi;
    mobi_quant_sse( c, mf, offset, neg_shift, &lo, &hi );
    return lo;
}

static ALWAYS_INLINE int16x8_t mobi_quant8_neon( int16x8_t c, uint16x8_t mf, int32x4_t offset, int32x4_t neg_shift )
{
    __m128i lo, hi;
    mobi_quant_sse( c, mf, offset, neg_shift, &lo, &hi );
    return vcombine_s16( vmovn_s32( lo ), vmovn_s32( hi ) );
}

/* One nibble per byte of m, in memory order: 0xf where the byte is non-zero. */
static ALWAYS_INLINE uint64_t mobi_nibble_mask_neon( uint8x16_t m )
{
    const __m128i nz = _mm_xor_si128( _mm_cmpeq_epi8( m, MOBI_ZERO ), _mm_set1_epi8( -1 ) );
    const __m128i t = _mm_and_si128( _mm_srli_epi16( nz, 4 ), _mm_set1_epi16( 0xff ) );
    return (uint64_t)_mm_cvtsi128_si64( _mm_packus_epi16( t, t ) );
}

#endif
