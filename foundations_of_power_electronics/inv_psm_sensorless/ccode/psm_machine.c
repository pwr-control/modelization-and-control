/*
 * SPDX-License-Identifier: MIT
 * The machine as the control sees it: see psm_machine.h.
 */
#include <psm_machine.h>
#include <psm_vec.h>

int psm_data_check(const PSM_DATA *m)
{
	PSM_BASE b;
	PSM_PAR p;

	if (!(m->pole_pairs >= 1.0f && m->pole_pairs < 200.0f && m->pole_pairs == floorf(m->pole_pairs)))
		return 1;
	if (!(m->n_nom > 0.0f))
		return 2;
	if (!(m->i_nom > 0.0f))
		return 3;
	if (!(m->psi_m > 0.0f))
		return 7;
	psm_base_init(&b, m);
	psm_par_init(&p, &b, m);
	if (!(p.rs > 0.0f && p.rs < 0.3f))
		return 4;
	if (!(p.ld > 0.02f && p.ld < 4.0f))
		return 5;
	if (!(p.lq > 0.02f && p.lq < 4.0f && p.lq > 0.7f*p.ld))
		return 6;
	return 0;
}

void psm_base_init(PSM_BASE *b, const PSM_DATA *m)
{
	b->omega = m->n_nom*(PSM_2PI/60.0f)*m->pole_pairs;
	b->n = m->n_nom;
	b->i = m->i_nom*PSM_SQRT2;
	b->u = m->psi_m*b->omega;
	b->torque = 1.5f*m->pole_pairs*m->psi_m*b->i;
	b->power = 1.5f*b->u*b->i;
}

void psm_par_init(PSM_PAR *p, const PSM_BASE *b, const PSM_DATA *m)
{
	p->rs = m->rs*b->i/b->u;
	p->ld = m->ld*b->omega*b->i/b->u;
	p->lq = m->lq*b->omega*b->i/b->u;
	p->psi_m = 1.0f;
}

float psm_mtpa(const PSM_PAR *p, float iq)
{
	const float dl = p->lq - p->ld;
	float a;

	if (dl < 0.01f)
		return 0.0f;
	a = 0.5f*p->psi_m/dl;
	return a - sqrtf(a*a + iq*iq);
}
