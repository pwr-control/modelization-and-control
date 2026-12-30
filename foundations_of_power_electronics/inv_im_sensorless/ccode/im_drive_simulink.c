/*
 * SPDX-License-Identifier: MIT
 * im_drive_process() for a C Caller block of Simulink: see im_drive_simulink.h.
 */
#include <im_drive.h>
#include <im_drive_simulink.h>

static IM_DRIVE drive;
static int drive_initialized = 0;

static void load(const float *plate, const float *inverter, const float *v)
{
	const IM_NAMEPLATE p = {plate[0], plate[1], plate[2], plate[3], plate[4], plate[5]};
	const IM_INVERTER i = {inverter[0], inverter[1], inverter[2], inverter[3], inverter[4], inverter[5], inverter[6]};
	IM_SETTINGS s;

	s.ramp = *v++;
	s.psi_ref = *v++;
	s.i_max = *v++;
	s.i_listen = *v++;
	s.i_flux = *v++;
	s.t_flux = *v++;
	s.i_brake = *v++;
	s.t_brake = *v++;
	s.k_brake = *v++;
	s.n_brakes = (int)*v++;
	s.i_start = *v++;
	s.a_start = *v++;
	s.w_switch = *v++;
	s.f_current = *v++;
	s.kp_w = *v++;
	s.ki_w = *v++;
	s.kp_psi = *v++;
	s.ki_psi = *v++;
	s.u_margin = *v++;
	s.p_brake = *v++;
	s.g = *v++;
	s.f_pll = *v++;
	s.d_pll = *v++;
	s.f_speed = *v++;
	s.w_max = *v++;
	s.quality = *v++;
	s.w_min = *v++;
	s.t_lost = *v++;
	s.n_tries = (int)*v++;
	s.udc_low = *v++;
	s.udc_back = *v++;
	im_drive_init(&drive, &p, &i, &s);
}

IM_DRIVE_OUTPUT im_drive_process_simulink(unsigned char reset, unsigned char run, unsigned char identify, float n_ref,
		float i_u, float i_v, float i_w, float u_dc, const float *plate, const float *inverter, const float *settings)
{
	const IM_DRIVE_INPUT in = {i_u, i_v, i_w, u_dc, n_ref, run, identify};
	const IM_DRIVE *d = &drive;
	IM_DRIVE_OUTPUT out;

	if (!drive_initialized || reset) {
		load(plate, inverter, settings);
		drive_initialized = 1;
	}
	im_drive_process(&drive, &in);

	out.duty_u = d->duty[0];
	out.duty_v = d->duty[1];
	out.duty_w = d->duty[2];
	out.pwm_on = (float)d->pwm_on;
	out.state = (float)d->state;
	out.fault = (float)d->fault;
	out.identified = (float)d->identified;
	out.n_ref = d->w_ref*d->base.n;
	out.n_hat = d->n_hat;
	out.torque_hat = d->torque_hat;
	out.theta_hat = d->obsv.theta;
	out.psi_ref = d->psi_ref;
	out.psi_hat = d->state >= IM_FLUX && d->state <= IM_CLOSED ? d->obsv.psi : 0.0f;
	out.i_d_ref = d->i_ref.x;
	out.i_q_ref = d->i_ref.y;
	out.i_d = d->obsv.idq.x;
	out.i_q = d->obsv.idq.y;
	out.u = im_abs(d->u1);
	out.rs = d->par.rs;
	out.lsigma = d->par.lsigma;
	out.rr = d->par.rr;
	out.lm = d->par.lm;
	return out;
}
