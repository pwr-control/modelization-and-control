/*
 * SPDX-License-Identifier: MIT
 * Space vectors as pairs of floats: x along alpha (or d), y along beta (or q).
 */
#ifndef _IM_VEC_
#define _IM_VEC_

#include <math.h>

#define IM_PI					3.14159265358979f
#define IM_2PI					6.28318530717958f
#define IM_SQRT2				1.41421356237310f
#define IM_SQRT3				1.73205080756888f

typedef struct im_vec_s {
	float	x;
	float	y;
} im_vec_t;
#define IM_VEC im_vec_t

static inline IM_VEC im_vec(float x, float y)
{
	IM_VEC v;
	v.x = x;
	v.y = y;
	return v;
}

static inline IM_VEC im_add(IM_VEC a, IM_VEC b)
{
	return im_vec(a.x + b.x, a.y + b.y);
}

static inline IM_VEC im_sub(IM_VEC a, IM_VEC b)
{
	return im_vec(a.x - b.x, a.y - b.y);
}

static inline IM_VEC im_scale(IM_VEC a, float k)
{
	return im_vec(k*a.x, k*a.y);
}

/* a*b, as complex numbers */
static inline IM_VEC im_mul(IM_VEC a, IM_VEC b)
{
	return im_vec(a.x*b.x - a.y*b.y, a.x*b.y + a.y*b.x);
}

/* a*conj(b) */
static inline IM_VEC im_mulc(IM_VEC a, IM_VEC b)
{
	return im_vec(a.x*b.x + a.y*b.y, a.y*b.x - a.x*b.y);
}

static inline float im_abs2(IM_VEC a)
{
	return a.x*a.x + a.y*a.y;
}

static inline float im_abs(IM_VEC a)
{
	return sqrtf(im_abs2(a));
}

/* a/b */
static inline IM_VEC im_div(IM_VEC a, IM_VEC b)
{
	return im_scale(im_mulc(a, b), 1.0f/fmaxf(im_abs2(b), 1.0e-20f));
}

/* exp(j*angle) */
static inline IM_VEC im_unit(float angle)
{
	return im_vec(cosf(angle), sinf(angle));
}

static inline float im_limit(float x, float low, float high)
{
	return x > high ? high : (x < low ? low : x);
}

/* angle between -pi and pi; x must stay within a few turns */
static inline float im_wrap(float x)
{
	return x - IM_2PI*floorf((x + IM_PI)*(1.0f/IM_2PI));
}

#endif
