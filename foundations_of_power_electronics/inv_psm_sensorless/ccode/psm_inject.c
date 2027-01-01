/*
 * SPDX-License-Identifier: MIT
 * Angle of the magnets at standstill and at low speed, from the saliency of the machine: see psm_inject.h.
 */
#include <psm_inject.h>

#define STEP	(PSM_2PI/(float)PSM_INJECT_N)

void psm_inject_init(PSM_INJECT_T *x, const PSM_PAR *p, float u, float ts, float omega_b)
{
	x->u = u;
	x->k = fmaxf(u*ts*omega_b/(2.0f*sinf(0.5f*STEP))*(1.0f/p->ld - 1.0f/p->lq), 1.0e-4f);
	x->fade = ts/PSM_INJECT_FADE;
	psm_inject_start(x, psm_vec(0.0f, 0.0f));
}

void psm_inject_start(PSM_INJECT_T *x, PSM_VEC idq)
{
	int k;

	for (k = 0; k < PSM_INJECT_N; k++) {
		x->i[k] = idq;
		x->e[k] = 0.0f;
	}
	x->mean = idq;
	x->delta = x->level = 0.0f;
	x->n = 0;
}

void psm_inject_turn(PSM_INJECT_T *x)
{
	int k;

	for (k = 0; k < PSM_INJECT_N; k++) {
		x->i[k] = psm_scale(x->i[k], -1.0f);
		x->e[k] = -x->e[k];
	}
	x->mean = psm_scale(x->mean, -1.0f);
}

float psm_inject_process(PSM_INJECT_T *x, PSM_VEC idq, int on)
{
	const float a = STEP*(float)x->n;
	PSM_VEC sum = psm_vec(0.0f, 0.0f);
	float e = 0.0f;
	int k;

	x->i[x->n] = idq;
	for (k = 0; k < PSM_INJECT_N; k++)
		sum = psm_add(sum, x->i[k]);
	x->mean = psm_scale(sum, 1.0f/(float)PSM_INJECT_N);

	x->e[x->n] = 2.0f*(idq.y - x->mean.y)*sinf(a - 1.5f*STEP);
	for (k = 0; k < PSM_INJECT_N; k++)
		e += x->e[k];
	x->delta = psm_limit(e/((float)PSM_INJECT_N*x->k*fmaxf(x->level, 0.2f)), -PSM_INJECT_LIMIT, PSM_INJECT_LIMIT);

	x->level = psm_limit(x->level + (on ? x->fade : -x->fade), 0.0f, 1.0f);
	x->n = x->n + 1 < PSM_INJECT_N ? x->n + 1 : 0;
	return x->level*x->u*cosf(a);
}
