/*
 * SPDX-License-Identifier: MIT
 * Space vectors as pairs of floats: x along alpha (or d), y along beta (or q).
 */
#ifndef _PSM_VEC_
#define _PSM_VEC_

#include <math.h>

#define PSM_PI					3.14159265358979f
#define PSM_2PI					6.28318530717958f
#define PSM_SQRT2				1.41421356237310f
#define PSM_SQRT3				1.73205080756888f

typedef struct psm_vec_s {
	float	x;
	float	y;
} psm_vec_t;
#define PSM_VEC psm_vec_t

static inline PSM_VEC psm_vec(float x, float y)
{
	PSM_VEC v;
	v.x = x;
	v.y = y;
	return v;
}

static inline PSM_VEC psm_add(PSM_VEC a, PSM_VEC b)
{
	return psm_vec(a.x + b.x, a.y + b.y);
}

static inline PSM_VEC psm_sub(PSM_VEC a, PSM_VEC b)
{
	return psm_vec(a.x - b.x, a.y - b.y);
}

static inline PSM_VEC psm_scale(PSM_VEC a, float k)
{
	return psm_vec(k*a.x, k*a.y);
}

/* a*b, as complex numbers */
static inline PSM_VEC psm_mul(PSM_VEC a, PSM_VEC b)
{
	return psm_vec(a.x*b.x - a.y*b.y, a.x*b.y + a.y*b.x);
}

/* a*conj(b) */
static inline PSM_VEC psm_mulc(PSM_VEC a, PSM_VEC b)
{
	return psm_vec(a.x*b.x + a.y*b.y, a.y*b.x - a.x*b.y);
}

static inline float psm_abs2(PSM_VEC a)
{
	return a.x*a.x + a.y*a.y;
}

static inline float psm_abs(PSM_VEC a)
{
	return sqrtf(psm_abs2(a));
}

/* a/b */
static inline PSM_VEC psm_div(PSM_VEC a, PSM_VEC b)
{
	return psm_scale(psm_mulc(a, b), 1.0f/fmaxf(psm_abs2(b), 1.0e-20f));
}

/* exp(j*angle) */
static inline PSM_VEC psm_unit(float angle)
{
	return psm_vec(cosf(angle), sinf(angle));
}

static inline float psm_limit(float x, float low, float high)
{
	return x > high ? high : (x < low ? low : x);
}

/* angle between -pi and pi; x must stay within a few turns */
static inline float psm_wrap(float x)
{
	return x - PSM_2PI*floorf((x + PSM_PI)*(1.0f/PSM_2PI));
}

#endif
