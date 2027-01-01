/*
 * SPDX-License-Identifier: MIT
 * Speed and angle of the rotor before the start: see psm_listen.h.
 */
#include <psm_listen.h>

void psm_listen_init(PSM_LISTEN_T *l, float ts, float omega_b, float small)
{
	l->small = small;
	l->n_block = (int)fmaxf(PSM_LISTEN_BLOCK/(ts*omega_b) + 0.5f, 2.0f);
	l->time = (float)l->n_block*ts*omega_b;
	psm_listen_start(l, 0.0f, 0.0f, psm_vec(0.0f, 0.0f));
}

void psm_listen_start(PSM_LISTEN_T *l, float rs, float lq, PSM_VEC i)
{
	const PSM_VEC zero = psm_vec(0.0f, 0.0f);

	l->rs = rs;
	l->lq = lq;
	l->n = 0;
	l->blocks = 0;
	l->i_block = i;
	l->acc = l->old = l->ref = l->sx = l->sy = l->syx = l->flux = zero;
	l->sxx = l->syy = 0.0f;
	l->omega = l->quality = 0.0f;
}

static void solve(PSM_LISTEN_T *l)
{
	const float n = (float)(l->blocks - 1);
	const PSM_VEC mx = psm_scale(l->sx, 1.0f/n);
	const PSM_VEC my = psm_scale(l->sy, 1.0f/n);
	const float vxx = fmaxf(l->sxx/n - psm_abs2(mx), 1.0e-14f);
	const float vyy = fmaxf(l->syy/n - psm_abs2(my), 1.0e-14f);
	const PSM_VEC vyx = psm_sub(psm_scale(l->syx, 1.0f/n), psm_mulc(my, mx));
	const PSM_VEC z = psm_scale(vyx, 1.0f/vxx);
	const PSM_VEC c = psm_div(psm_sub(my, psm_mul(z, mx)), psm_vec(1.0f - z.x, -z.y));
	float half, e_mean;

	l->quality = psm_abs2(vyx)/(vxx*vyy);
	l->omega = atan2f(z.y, z.x)/l->time;
	half = 0.5f*l->omega*l->time;
	/* the mean of a block is shorter than the vector, and it is the value in the middle of the block */
	e_mean = fabsf(half) > 1.0e-3f ? sinf(half)/half : 1.0f;
	l->flux = psm_div(psm_mul(psm_sub(l->old, c), psm_unit(half)), psm_vec(0.0f, l->omega*e_mean));
}

int psm_listen_process(PSM_LISTEN_T *l, PSM_VEC u, PSM_VEC i)
{
	PSM_VEC y;
	int small;

	if (l->blocks >= PSM_LISTEN_BLOCKS)
		return 1;
	l->acc = psm_add(l->acc, psm_sub(u, psm_scale(i, l->rs)));
	if (++l->n < l->n_block)
		return 0;

	y = psm_sub(psm_scale(l->acc, 1.0f/(float)l->n_block), psm_scale(psm_sub(i, l->i_block), l->lq/l->time));
	l->acc = psm_vec(0.0f, 0.0f);
	l->n = 0;
	l->i_block = i;
	small = psm_abs(y) < l->small;
	if (l->blocks == 0)
		l->ref = y;
	y = psm_sub(y, l->ref);
	if (l->blocks > 0) {
		l->sx = psm_add(l->sx, l->old);
		l->sy = psm_add(l->sy, y);
		l->sxx += psm_abs2(l->old);
		l->syy += psm_abs2(y);
		l->syx = psm_add(l->syx, psm_mulc(y, l->old));
	}
	l->old = y;
	l->blocks++;
	if (l->blocks < PSM_LISTEN_FAST)
		return 0;
	if (small) {
		l->omega = l->quality = 0.0f;
		return 1;
	}
	solve(l);
	return l->blocks >= PSM_LISTEN_BLOCKS || (l->quality > PSM_LISTEN_QUALITY && fabsf(l->omega)*l->time*(float)l->blocks > PSM_LISTEN_ANGLE);
}
