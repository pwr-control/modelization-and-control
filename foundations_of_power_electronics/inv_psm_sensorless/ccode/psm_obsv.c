/*
 * SPDX-License-Identifier: MIT
 * Adaptive observer of a permanent magnet synchronous machine: see psm_obsv.h.
 */
#include <psm_obsv.h>

/* the term -w_hat*xi of chi: whole below the first speed, zero above the second; at high speed it amplifies the errors of the voltage */
#define W_FADE_LOW		0.2f	/* [pu] */
#define W_FADE_HIGH		0.4f

void psm_gains_init(PSM_GAINS *g, const PSM_PAR *p, float omega_b, float w_i, float w_chi, float w_gamma, float k_psi, float w_a, float w_as)
{
	g->kp = w_i/omega_b*p->lq - p->rs;
	g->ki = w_chi/omega_b*w_i/omega_b*p->lq;
	g->g = w_gamma/omega_b*w_i/omega_b*p->lq;
	g->k_psi = k_psi;
	g->ka = 2.0f*w_a;
	g->kai = w_a*w_a;
	g->kas = 2.0f*w_as;
	g->kais = w_as*w_as;
}

void psm_obsv_init(PSM_OBSV *o, float ts, float omega_b)
{
	const PSM_VEC zero = psm_vec(0.0f, 0.0f);
	const PSM_PAR p = {0.0f, 1.0f, 1.0f, 1.0f};
	const PSM_GAINS g = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

	o->ts = ts;
	o->omega_b = omega_b;
	o->h = ts*omega_b;
	psm_obsv_start(o, &p, &g, 0.0f, 0.0f, zero);
}

void psm_obsv_start(PSM_OBSV *o, const PSM_PAR *p, const PSM_GAINS *g, float theta, float omega, PSM_VEC i)
{
	const PSM_VEC idq = psm_mulc(i, psm_unit(theta));

	o->par = *p;
	o->gain = *g;
	o->theta = psm_wrap(theta);
	o->theta_0 = psm_wrap(theta + omega*o->h);
	o->omega_hat = o->omega = o->omega_0 = omega;
	o->i_hat = o->idq = idq;
	o->psi_hat = psm_vec(p->psi_m + p->ld*idq.x, p->lq*idq.y);
	o->chi = psm_vec(0.0f, 0.0f);
	o->x0 = o->delta = 0.0f;
	o->psi = p->psi_m + (p->ld - p->lq)*idq.x;
}

void psm_obsv_process(PSM_OBSV *o, PSM_VEC i_ab, PSM_VEC u_ab, float ds, float c)
{
	const PSM_PAR *p = &o->par;
	const PSM_GAINS *g = &o->gain;
	const float h = o->h;
	const float w = o->omega_hat;
	const PSM_VEC r = psm_unit(o->theta_0);
	const PSM_VEC i = psm_mulc(i_ab, r);
	const PSM_VEC e = psm_sub(i, o->i_hat);
	const PSM_VEC psi = o->psi_hat;
	const PSM_VEC chi = o->chi;
	const PSM_VEC eps = psm_add(psm_scale(psm_sub(psi, psm_scale(i, p->lq)), w), chi);
	const PSM_VEC xi = psm_vec(-g->k_psi*(psi.x - p->psi_m - p->ld*i.x), -g->k_psi*(psi.y - p->lq*i.y));
	const float m = w*psm_limit((W_FADE_HIGH - fabsf(w))/(W_FADE_HIGH - W_FADE_LOW), 0.0f, 1.0f);
	PSM_VEC half, u, d;
	float w0;

	/* frame */
	o->delta = w < 0.0f ? atan2f(-eps.y, -eps.x) : atan2f(eps.y, eps.x);
	o->psi = psm_abs(eps)/fmaxf(fabsf(w), 0.001f);
	w0 = w + (c*g->ka*o->delta + (1.0f - c)*g->kas*ds + o->x0)/o->omega_b;
	o->x0 += o->ts*(c*g->kai*o->delta + (1.0f - c)*g->kais*ds);
	o->theta = o->theta_0;
	o->omega_0 = w0;
	o->idq = i;
	o->theta_0 = psm_wrap(o->theta_0 + w0*h);

	/* the frame turns by w0*h in this step: everything is added in the middle */
	half = psm_unit(-0.5f*w0*h);
	u = psm_mul(psm_mulc(u_ab, r), half);
	d = psm_add(psm_sub(u, psm_scale(i, p->rs)), xi);
	o->psi_hat = psm_mul(psm_add(psm_mul(psi, half), psm_scale(d, h)), half);
	d.x = c*(-g->ki*e.y - m*xi.x) - (1.0f - c)*g->k_psi*chi.x;
	d.y = c*(g->ki*e.x - m*xi.y) - (1.0f - c)*g->k_psi*chi.y;
	o->chi = psm_mul(psm_add(psm_mul(chi, half), psm_scale(d, h)), half);
	d.x = u.x - p->rs*o->i_hat.x + g->kp*e.x + w*psi.y + chi.y + (w0 - w)*p->ld*i.y;
	d.y = u.y - p->rs*o->i_hat.y + g->kp*e.y - w*psi.x - chi.x - (w0 - w)*p->lq*i.x;
	o->i_hat.x += h/p->ld*d.x;
	o->i_hat.y += h/p->lq*d.y;
	o->omega_hat += h*g->g*((psi.y - p->ld*i.y)*e.x - (psi.x - p->lq*i.x)*e.y);
	o->omega = o->omega_hat + o->x0/o->omega_b;
}
