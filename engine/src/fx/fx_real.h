/*
 * fx_real.h: floating-point precision selection for FX chip geometry/math.
 * Uses 32-bit float and single-precision math on N64 (MIPS R4300i) to
 * double L1 D-cache density and avoid 64-bit double overhead.
 */
#ifndef PS64_FX_REAL_H
#define PS64_FX_REAL_H

#include <math.h>

#ifdef N64
typedef float fx_real;
#define fx_sqrt(x)     sqrtf(x)
#define fx_fabs(x)     fabsf(x)
#define fx_floor(x)    floorf(x)
#define fx_ceil(x)     ceilf(x)
#define fx_sin(x)      sinf(x)
#define fx_cos(x)      cosf(x)
#define fx_tan(x)      tanf(x)
#define fx_atan2(y, x) atan2f(y, x)
#define fx_pow(a, b)   powf(a, b)
#define fx_log(x)      logf(x)
#define fx_round(x)    roundf(x)
#define fx_fmod(a, b)  fmodf(a, b)
#define fx_ldexp(x, n) ldexpf(x, n)
#else
typedef double fx_real;
#define fx_sqrt(x)     sqrt(x)
#define fx_fabs(x)     fabs(x)
#define fx_floor(x)    floor(x)
#define fx_ceil(x)     ceil(x)
#define fx_sin(x)      sin(x)
#define fx_cos(x)      cos(x)
#define fx_tan(x)      tan(x)
#define fx_atan2(y, x) atan2(y, x)
#define fx_pow(a, b)   pow(a, b)
#define fx_log(x)      log(x)
#define fx_round(x)    round(x)
#define fx_fmod(a, b)  fmod(a, b)
#define fx_ldexp(x, n) ldexp(x, n)
#endif

#endif
