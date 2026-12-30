/*
 * SPDX-License-Identifier: MIT
 * The motor as the control sees it: the nameplate, the base values and four parameters.
 */
#include <im_motor.h>
#include <im_vec.h>

#define IM_LSIGMA_TYPICAL		0.20f		/* catalogues of 22 kW motors: 0.16 to 0.28 */
#define IM_LSAT_TYPICAL			0.35f

int im_nameplate_check(const IM_NAMEPLATE *n)
{
	const float pin = IM_SQRT3*n->u_nom*n->i_nom*n->cosphi;
	const float pp = floorf(60.0f*n->f_nom/fmaxf(n->n_nom, 1.0f));

	if (!(n->u_nom > 50.0f))
		return 2;
	if (!(n->i_nom > 0.1f))
		return 3;
	if (!(n->f_nom > 10.0f))
		return 4;
	/* 60*f/n is a little more than a whole number: the number of pole pairs */
	if (!(pp >= 1.0f) || n->n_nom < 0.85f*60.0f*n->f_nom/pp)
		return 5;
	if (!(n->cosphi > 0.4f && n->cosphi < 1.0f))
		return 6;
	/* efficiency between 0.6 and 0.985, otherwise power, voltage, current and power factor are not of the same motor */
	if (!(n->p_nom > 0.6f*pin && n->p_nom < 0.985f*pin))
		return 1;
	return 0;
}

void im_base_init(IM_BASE *b, const IM_NAMEPLATE *n)
{
	b->u = n->u_nom*(IM_SQRT2/IM_SQRT3);
	b->i = n->i_nom*IM_SQRT2;
	b->omega = IM_2PI*n->f_nom;
	b->pole_pairs = floorf(60.0f*n->f_nom/n->n_nom);
	b->n = 60.0f*n->f_nom/b->pole_pairs;
	b->torque = 1.5f*b->pole_pairs*b->u/b->omega*b->i;
	b->eta = n->p_nom/(IM_SQRT3*n->u_nom*n->i_nom*n->cosphi);
	b->slip = 1.0f - n->n_nom/b->n;
}

/* Rated point: voltage 1, current 1 with the power factor of the nameplate, slip from the rated speed. With the leakage
 * inductance of a standard motor and with half of the losses in the stator winding the other two values follow. */
void im_par_typical(IM_PAR *p, const IM_BASE *b, float cosphi, float psi_k)
{
	const IM_VEC i = im_vec(cosphi, -sqrtf(1.0f - cosphi*cosphi));
	const float rs = 0.5f*(1.0f - b->eta)*cosphi;
	/* psi_s = (u - rs*i)/j, psi_r = psi_s - lsigma*i */
	const IM_VEC psi_s = im_vec(-rs*i.y, -(1.0f - rs*i.x));
	const IM_VEC psi_r = im_sub(psi_s, im_scale(i, IM_LSIGMA_TYPICAL));
	const float psi = im_abs(psi_r);
	const IM_VEC idq = im_scale(im_mulc(i, psi_r), 1.0f/psi);

	p->rs = rs;
	p->lsigma = IM_LSIGMA_TYPICAL;
	p->lm = psi/fmaxf(idq.x, 0.1f);
	p->lsat = IM_LSAT_TYPICAL;
	p->psi_k = psi_k;
	p->rr = fmaxf(b->slip, 0.002f)*psi/fmaxf(idq.y, 0.1f);
}

float im_magnetizing_current(const IM_PAR *p, float psi)
{
	return psi <= p->psi_k ? psi/p->lm : p->psi_k/p->lm + (psi - p->psi_k)/p->lsat;
}

float im_magnetizing_flux(const IM_PAR *p, float i)
{
	const float i_k = p->psi_k/p->lm;

	return i <= i_k ? i*p->lm : p->psi_k + (i - i_k)*p->lsat;
}

int im_par_plausible(const IM_PAR *p)
{
	return p->rs > 0.002f && p->rs < 0.15f && p->lsigma > 0.06f && p->lsigma < 0.45f && p->rr > 0.002f && p->rr < 0.10f
			&& p->lm > 0.7f && p->lm < 8.0f && p->lsat > 0.02f && p->lsat <= p->lm && p->u_err > -0.02f && p->u_err < 0.15f;
}
