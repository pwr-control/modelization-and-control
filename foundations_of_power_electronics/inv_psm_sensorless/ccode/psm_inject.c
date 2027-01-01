/*
 * SPDX-License-Identifier: MIT
 * Angle of the magnets at standstill and at low speed, from the saliency of the machine: see psm_inject.h.
 */
#include <psm_inject.h>

void psm_inject_init(PSM_INJECT_T *x, const PSM_PAR *p, float u, float f, float ts, float omega_b)
{
	x->size = (int)psm_limit(1.0f/(f*ts) + 0.5f, 8.0f, (float)PSM_INJECT_SIZE);
	x->a = PSM_2PI/(float)x->size;
	x->u = u;
	x->k = fmaxf(u*ts*omega_b/(2.0f*sinf(0.5f*x->a))*(1.0f/p->ld - 1.0f/p->lq), 1.0e-4f);
	x->fade = ts/PSM_INJECT_FADE;
	psm_inject_start(x, psm_vec(0.0f, 0.0f));
}

void psm_inject_start(PSM_INJECT_T *x, PSM_VEC idq)
{
	int k;

	for (k = 0; k < PSM_INJECT_SIZE; k++) {
		x->i[k] = idq;
		x->e[k] = 0.0f;
	}
	x->i_sum = psm_scale(idq, (float)x->size);
	x->i_new = psm_vec(0.0f, 0.0f);
	x->e_sum = x->e_new = 0.0f;
	x->mean = idq;
	x->delta = x->level = 0.0f;
	x->n = 0;
}

void psm_inject_turn(PSM_INJECT_T *x)
{
	int k;

	/* the currents change their sign, the error of the angle does not */
	for (k = 0; k < PSM_INJECT_SIZE; k++)
		x->i[k] = psm_scale(x->i[k], -1.0f);
	x->i_sum = psm_scale(x->i_sum, -1.0f);
	x->i_new = psm_scale(x->i_new, -1.0f);
	x->mean = psm_scale(x->mean, -1.0f);
}

float psm_inject_process(PSM_INJECT_T *x, PSM_VEC idq, int on)
{
	const int n = x->n;
	const float phase = x->a*(float)n;
	const float share = 1.0f/(float)x->size;
	float e;

	x->i_sum = psm_add(x->i_sum, psm_sub(idq, x->i[n]));
	x->i_new = psm_add(x->i_new, idq);
	x->i[n] = idq;
	x->mean = psm_scale(x->i_sum, share);

	e = 2.0f*(idq.y - x->mean.y)*sinf(phase - 1.5f*x->a);
	x->e_sum += e - x->e[n];
	x->e_new += e;
	x->e[n] = e;
	x->delta = psm_limit(x->e_sum*share/(x->k*fmaxf(x->level, 0.2f)), -PSM_INJECT_LIMIT, PSM_INJECT_LIMIT);

	x->level = psm_limit(x->level + (on ? x->fade : -x->fade), 0.0f, 1.0f);
	if (++x->n >= x->size) {
		x->n = 0;
		x->i_sum = x->i_new;
		x->e_sum = x->e_new;
		x->i_new = psm_vec(0.0f, 0.0f);
		x->e_new = 0.0f;
	}
	return x->level*x->u*cosf(phase);
}
