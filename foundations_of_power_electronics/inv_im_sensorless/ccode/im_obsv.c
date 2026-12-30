/*
 * SPDX-License-Identifier: MIT
 * Rotor flux and speed of an induction motor with bemf_obsv of the library, unchanged.
 * Theory: note im_sensorless_fan of the repository repositories-documentation, section 6.
 */
#include <im_obsv.h>

/* bemf_obsv compares the angle of its state with the flux of three samples before */
#define IM_OBSV_DELAY			3.0f

void im_obsv_par(IM_OBSV *o, const IM_PAR *p)
{
	o->obsv.motorc_rs_norm = p->rs;
	o->obsv.motorc_ls_norm = p->lsigma;
	o->par = *p;
}

void im_obsv_init(IM_OBSV *o, const IM_PAR *p, float ts, float omega_b, float g, float omega_n, float damping, float f_speed,
		float omega_lim)
{
	bemf_obsv_init(&o->obsv, g, 0.0f, g, 0.0f, omega_b, 1.0f, 0.0f, 0.0f, 0.0f, omega_n*omega_n*ts, 2.0f*damping*omega_n*ts,
			IM_OBSV_DELAY*omega_b*ts, 0.0f, f_speed);
	bemf_obsv_ts(&o->obsv, ts);
	obsv_omega_flt_init(&o->obsv);
	o->omega_lim = omega_lim;
	im_obsv_par(o, p);
	im_obsv_start(o, im_vec(0.0f, 0.0f), im_vec(0.0f, 0.0f), 0.0f);
}

void im_obsv_start(IM_OBSV *o, IM_VEC psi, IM_VEC i, float omega)
{
	BEMF_OBSV *f = &o->obsv;
	const IM_VEC back = im_unit(-omega*f->motorc_omega_bez*f->ts);		/* one sample before */
	IM_VEC p = im_mul(psi, back);

	bemf_obsv_reset(f);
	f->psi_ls_alpha_hat = f->motorc_ls_norm*i.x;
	f->psi_ls_beta_hat = f->motorc_ls_norm*i.y;
	f->psi_s_alpha_hat = p.x + f->psi_ls_alpha_hat;
	f->psi_s_beta_hat = p.y + f->psi_ls_beta_hat;
	p = im_mul(p, back);
	f->psi_r_alpha_hat_hat = p.x;
	f->psi_r_beta_hat_hat = p.y;
	p = im_mul(p, back);
	f->psi_r_alpha_hat = p.x;
	f->psi_r_beta_hat = p.y;
	f->theta_hat = atan2f(psi.y, psi.x);
	f->omega_hat = omega;
	f->omega_hat_flt = omega;
	o->psi_i = im_abs(psi);
	o->slip = 0.0f;
}

void im_obsv_process(IM_OBSV *o, IM_VEC u, IM_VEC i)
{
	BEMF_OBSV *f = &o->obsv;

	/* before the call: angle at this sample */
	o->theta = f->theta_hat;
	o->omega_s = f->omega_hat_flt;
	o->idq = im_mulc(i, im_unit(f->theta_hat));

	/* in place of the flux of the magnets */
	f->motorc_psi_m_norm = o->psi_i;
	bemf_obsv_process(f, u.x, u.y, i.x, i.y, 1.0f);
	f->omega_hat = im_limit(f->omega_hat, -o->omega_lim, o->omega_lim);
	f->omega_hat_flt = im_limit(f->omega_hat_flt, -o->omega_lim, o->omega_lim);

	/* current model (amplitude only), amplitude of the flux, slip, speed of the rotor */
	o->psi_i += f->ts*f->motorc_omega_bez*o->par.rr*(o->idq.x - im_magnetizing_current(&o->par, o->psi_i));
	o->psi = sqrtf(f->psi_r_alpha_hat*f->psi_r_alpha_hat + f->psi_r_beta_hat*f->psi_r_beta_hat);
	o->slip += f->omega_flt_g0*(o->par.rr*o->idq.y/fmaxf(o->psi, 0.1f) - o->slip);
	o->omega_r = o->omega_s - o->slip;
}
