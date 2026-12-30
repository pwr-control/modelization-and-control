/*
 * SPDX-License-Identifier: MIT
 * Speed of the rotor from a constant current, before the start: see im_listen.h.
 */
#include <im_listen.h>

void im_listen_init(IM_LISTEN_T *l, float ts, float omega_b)
{
	l->omega_b = omega_b;
	l->n_skip = (int)(IM_LISTEN_SKIP/ts + 0.5f);
	l->n_block = (int)(IM_LISTEN_BLOCK/ts + 0.5f);
	im_listen_start(l);
}

void im_listen_start(IM_LISTEN_T *l)
{
	const IM_VEC zero = im_vec(0.0f, 0.0f);

	l->n = 0;
	l->blocks = 0;
	l->acc = l->old = l->ref = l->sx = l->sy = l->syx = l->steady = l->induced = zero;
	l->sxx = l->syy = 0.0f;
	l->omega = l->quality = 0.0f;
}

static void solve(IM_LISTEN_T *l)
{
	const float n = (float)(l->blocks - 1);
	const float time = IM_LISTEN_BLOCK*l->omega_b;
	const IM_VEC mx = im_scale(l->sx, 1.0f/n);
	const IM_VEC my = im_scale(l->sy, 1.0f/n);
	const float vxx = fmaxf(l->sxx/n - im_abs2(mx), 1.0e-14f);
	const float vyy = fmaxf(l->syy/n - im_abs2(my), 1.0e-14f);
	const IM_VEC vyx = im_sub(im_scale(l->syx, 1.0f/n), im_mulc(my, mx));
	const IM_VEC z = im_scale(vyx, 1.0f/vxx);
	const IM_VEC c = im_div(im_sub(my, im_mul(z, mx)), im_vec(1.0f - z.x, -z.y));

	l->quality = im_abs2(vyx)/(vxx*vyy);
	l->omega = atan2f(z.y, z.x)/time;
	l->steady = im_add(c, l->ref);
	/* the mean of the last block is the value in its middle: half a block to the last sample */
	l->induced = im_mul(im_sub(l->old, c), im_unit(0.5f*l->omega*time));
}

int im_listen_process(IM_LISTEN_T *l, IM_VEC u)
{
	IM_VEC y;

	if (l->blocks >= IM_LISTEN_BLOCKS)
		return 1;
	if (++l->n <= l->n_skip)
		return 0;
	l->acc = im_add(l->acc, u);
	if (l->n < l->n_skip + l->n_block)
		return 0;

	y = im_scale(l->acc, 1.0f/(float)l->n_block);
	l->acc = im_vec(0.0f, 0.0f);
	l->n = l->n_skip;
	if (l->blocks == 0)
		l->ref = y;
	y = im_sub(y, l->ref);
	if (l->blocks > 0) {
		l->sx = im_add(l->sx, l->old);
		l->sy = im_add(l->sy, y);
		l->sxx += im_abs2(l->old);
		l->syy += im_abs2(y);
		l->syx = im_add(l->syx, im_mulc(y, l->old));
	}
	l->old = y;
	l->blocks++;
	if (l->blocks != IM_LISTEN_FAST && l->blocks < IM_LISTEN_BLOCKS)
		return 0;
	solve(l);
	return l->blocks >= IM_LISTEN_BLOCKS || (l->quality > IM_LISTEN_FAST_QUALITY && fabsf(l->omega) > IM_LISTEN_FAST_OMEGA);
}
