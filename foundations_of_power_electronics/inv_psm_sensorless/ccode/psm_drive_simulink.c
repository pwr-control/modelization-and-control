/*
 * SPDX-License-Identifier: MIT
 * psm_drive_process() for a C Caller block of Simulink: see psm_drive_simulink.h.
 */
#include <psm_drive.h>
#include <psm_drive_simulink.h>

static PSM_DRIVE drive;
static int drive_initialized = 0;

static void load(const float *data, const float *inverter, const float *settings)
{
	const float *v;
	PSM_DATA m;
	PSM_INVERTER i;
	PSM_SETTINGS s;

	v = data;
	m.pole_pairs = *v++;
	m.n_nom = *v++;
	m.i_nom = *v++;
	m.rs = *v++;
	m.ld = *v++;
	m.lq = *v++;
	m.psi_m = *v++;

	v = inverter;
	i.ts = *v++;
	i.i_max = *v++;
	i.i_trip = *v++;
	i.t_dead = *v++;
	i.r_on = *v++;
	i.i_zero = *v++;
	i.m_max = *v++;
	i.udc_low = *v++;
	i.udc_back = *v++;
	i.udc_max = *v++;
	i.udc_hold = *v++;
	i.udc_top = *v++;
	i.udc_span = *v++;
	i.p_back = *v++;

	v = settings;
	s.ramp = *v++;
	s.i_max = *v++;
	s.i_weak = *v++;
	s.injection = (int)*v++;
	s.observer = (int)*v++;
	s.i_start = *v++;
	s.t_align = *v++;
	s.a_start = *v++;
	s.k_theta = *v++;
	s.w_release = *v++;
	s.w_hold = *v++;
	s.w_low = *v++;
	s.u_inject = *v++;
	s.f_inject = *v++;
	s.i_push = *v++;
	s.w_1 = *v++;
	s.w_2 = *v++;
	s.f_current = *v++;
	s.kp_w = *v++;
	s.ki_w = *v++;
	s.f_speed = *v++;
	s.ki_weak = *v++;
	s.u_margin = *v++;
	s.w_i = *v++;
	s.w_chi = *v++;
	s.w_gamma = *v++;
	s.k_psi = *v++;
	s.w_emf = *v++;
	s.w_follow = *v++;
	s.w_saliency = *v++;
	s.fb_p = *v++;
	s.fb_comp = *v++;
	s.w_pll = *v++;
	s.quality = *v++;
	s.w_min = *v++;
	s.t_brake = *v++;
	s.t_lost = *v++;
	s.n_tries = (int)*v++;

	psm_drive_init(&drive, &m, &i, &s);
}

PSM_DRIVE_OUTPUT psm_drive_process_simulink(unsigned char reset, unsigned char run, float n_ref, float i_u, float i_v, float i_w,
		float u_dc, const float *data, const float *inverter, const float *settings)
{
	const PSM_DRIVE_INPUT in = {i_u, i_v, i_w, u_dc, n_ref, run};
	const PSM_DRIVE *d = &drive;
	PSM_DRIVE_OUTPUT out;

	if (!drive_initialized || reset) {
		load(data, inverter, settings);
		drive_initialized = 1;
	}
	psm_drive_process(&drive, &in);

	out.duty_u = d->duty[0];
	out.duty_v = d->duty[1];
	out.duty_w = d->duty[2];
	out.pwm_on = (float)d->pwm_on;
	out.state = (float)d->state;
	out.fault = (float)d->fault;
	out.n_ref = d->w_ref*d->base.n;
	out.n_hat = d->n_hat;
	out.n_adapt = d->state >= PSM_BRAKE && d->state <= PSM_CLOSED ? d->w_hat*d->base.n : 0.0f;
	out.torque_hat = d->torque_hat;
	out.theta_hat = d->obsv.theta;
	out.psi_hat = d->state >= PSM_BRAKE && d->state <= PSM_CLOSED ? d->obsv.psi : 0.0f;
	out.i_d_ref = d->i_ref.x;
	out.i_q_ref = d->i_ref.y;
	out.i_d = d->obsv.idq.x;
	out.i_q = d->obsv.idq.y;
	out.u = psm_abs(d->u1);
	out.u_lim = d->u_lim;
	out.rs = d->par.rs;
	out.psi_m = d->par.psi_m;
	return out;
}
