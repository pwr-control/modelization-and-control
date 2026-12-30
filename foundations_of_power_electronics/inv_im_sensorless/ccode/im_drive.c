/*
 * SPDX-License-Identifier: MIT
 * Sensorless drive of a fan with a standard induction motor: see im_drive.h.
 */
#include <im_drive.h>

#define T_RAMP_LISTEN		0.005f		/* [s] rise of the constant current */
#define T_RAMP_FLUX			0.02f		/* [s] from the constant current to the current along the flux */
#define T_MEASURE_RS		0.25f		/* [s] at the end of the brake */
#define LEAKAGE_MIN			0.125f		/* [pu] standard motors have 0.15 to 0.30; star instead of delta makes it 3 times as */
#define LEAKAGE_MAX			0.375f		/* large, delta instead of star a third: no motor passes in both connections */

void im_settings_default(IM_SETTINGS *s)
{
	s->ramp = 0.1f;
	s->psi_ref = 0.90f;
	s->i_max = 1.3f;

	s->i_listen = 0.8f;
	s->i_flux = 1.2f;
	s->t_flux = 1.0f;
	s->i_brake = 1.2f;
	s->t_brake = 2.0f;
	s->k_brake = 40.0f;
	s->n_brakes = 4;
	s->i_start = 1.0f;
	s->a_start = 0.1f;
	s->w_switch = 0.1f;

	s->f_current = 200.0f;
	s->kp_w = 6.0f;
	s->ki_w = 6.0f;
	s->kp_psi = 1.0f;
	s->ki_psi = 5.0f;
	s->u_margin = 0.95f;
	s->p_brake = 0.005f;

	s->g = 0.05f;
	s->f_pll = 20.0f;
	s->d_pll = 1.0f;
	s->f_speed = 10.0f;
	s->w_max = 1.2f;

	s->quality = 0.5f;
	s->w_min = 0.03f;
	s->t_lost = 0.3f;
	s->n_tries = 5;
	s->udc_low = 0.65f;
	s->udc_back = 0.80f;
}

static void go(IM_DRIVE *d, int state)
{
	d->state = state;
	d->t = 0.0f;
	d->t_lost = 0.0f;
	d->i_old = d->i_ref;
	d->u_sum = 0.0f;
	d->n_sum = 0;
}

static void go_fault(IM_DRIVE *d, int fault)
{
	d->fault = fault;
	go(d, IM_FAULT);
}

/* PAUSE or OFF. The flux of the rotor decays with its time constant: after twice that one, 14 % is left and does no harm at the
 * next start; before, its voltage would push a large current into the inverter */
static void go_without_pwm(IM_DRIVE *d, int state)
{
	go(d, state);
	d->t_state = 2.0f*d->par.lm/(d->par.rr*d->base.omega);
}

/* a step of the constant current: from zero at the start, down from the current of the brake after it */
static void go_listen(IM_DRIVE *d, int after_brake)
{
	if (after_brake)
		d->i_dc = fmaxf(d->set.i_brake - d->set.i_listen, 0.25f*d->set.i_brake);
	else {
		d->i_dc = d->set.i_listen;
		d->i_ref = im_vec(0.0f, 0.0f);
		d->i_int = im_vec(0.0f, 0.0f);
		d->brakes = 0;
	}
	im_listen_start(&d->listen, after_brake ? d->set.i_brake : 0.0f);
	go(d, IM_LISTEN);
}

void im_drive_set_par(IM_DRIVE *d, const IM_PAR *p)
{
	d->par = *p;
	d->identified = 1;
	im_obsv_par(&d->obsv, p);
}

void im_drive_init(IM_DRIVE *d, const IM_NAMEPLATE *plate, const IM_INVERTER *inv, const IM_SETTINGS *set)
{
	const IM_VEC zero = im_vec(0.0f, 0.0f);

	d->plate = *plate;
	d->inv = *inv;
	if (set)
		d->set = *set;
	else
		im_settings_default(&d->set);
	d->state = IM_OFF;
	d->tries = d->identified = d->n_sum = d->pwm_on = d->brakes = 0;
	d->t = d->t_state = d->t_lost = d->w_seen = d->i_dc = d->leakage = d->u_sum = d->w_ref = d->angle = d->w_imposed = 0.0f;
	d->w_int = d->psi_int = d->psi_ref = d->u_lim = d->n_hat = d->torque_hat = 0.0f;
	d->i_ref = d->i_old = d->i_int = d->i = d->u1 = d->u2 = zero;
	d->duty[0] = d->duty[1] = d->duty[2] = 0.5f;
	d->psi_max = d->set.psi_ref;

	d->fault = im_nameplate_check(plate);
	if (d->fault != IM_FAULT_NONE) {
		d->state = IM_FAULT;
		return;
	}
	im_base_init(&d->base, plate);
	im_par_typical(&d->par, &d->base, plate->cosphi, d->set.psi_ref);
	d->par.rs += inv->r_on*d->base.i/d->base.u;
	d->par.u_err = inv->u_err/d->base.u;
	d->set.i_max = fminf(d->set.i_max, inv->i_max/d->base.i);
	d->set.i_flux = fminf(d->set.i_flux, d->set.i_max);
	d->set.i_brake = fminf(d->set.i_brake, d->set.i_max);
	d->set.i_start = fminf(d->set.i_start, d->set.i_max);
	d->set.i_listen = fminf(d->set.i_listen, d->set.i_max);

	im_listen_init(&d->listen, inv->ts, d->base.omega);
	im_obsv_init(&d->obsv, &d->par, inv->ts, d->base.omega, d->set.g, IM_2PI*d->set.f_pll, d->set.d_pll, d->set.f_speed,
			d->set.w_max);
}

/* resistance of the stator from the voltage at a constant current: it changes by half between a cold and a hot motor */
static void measured_rs(IM_DRIVE *d, float rs)
{
	const float typical = 0.5f*(1.0f - d->base.eta)*d->plate.cosphi + d->inv.r_on*d->base.i/d->base.u;

	d->par.rs = im_limit(rs, 0.3f*typical, 3.0f*typical);
	im_obsv_par(&d->obsv, &d->par);
}

/* the integrator takes the voltage of now, so that the change of frame and of reference makes no step */
static void bumpless(IM_DRIVE *d)
{
	const IM_OBSV *o = &d->obsv;
	const IM_VEC u = im_mulc(d->u1, im_unit(o->theta));

	d->i_int.x = u.x + o->omega_s*d->par.lsigma*o->idq.y;
	d->i_int.y = u.y - o->omega_s*(d->par.lsigma*o->idq.x + o->psi);
}

static void go_closed(IM_DRIVE *d)
{
	const IM_OBSV *o = &d->obsv;

	d->psi_ref = o->psi;
	d->psi_int = o->idq.x;
	d->w_int = o->idq.y;
	d->w_ref = o->omega_r;
	go(d, IM_CLOSED);
}

/* current that turns with an imposed frequency, from zero */
static void go_imposed(IM_DRIVE *d)
{
	d->angle = 0.0f;
	d->w_imposed = 0.0f;
	go(d, IM_IMPOSED);
}

/* end of LISTEN: the speed of the rotor decides the way */
static void after_listen(IM_DRIVE *d, int identify)
{
	const IM_LISTEN_T *l = &d->listen;
	const int turns = l->quality > d->set.quality && fabsf(l->omega) > d->set.w_min;
	const float alpha = d->par.rr/d->par.lm;
	const float w = turns ? l->omega : 0.0f;
	IM_VEC psi;

	d->w_seen = w;
	/* is it the motor of the nameplate, with its three wires? */
	d->leakage = turns ? 0.0f : im_listen_leakage(l, d->par.rs + d->par.rr);
	if (im_abs(im_sub(im_listen_current(l), d->i_ref)) > 0.3f*d->i_dc || (!turns && (d->leakage < LEAKAGE_MIN || d->leakage > LEAKAGE_MAX))) {
		go_fault(d, IM_FAULT_MOTOR);
		return;
	}
	if (!turns && d->identified != 1) {
		d->par.lsigma = d->leakage;
		im_obsv_par(&d->obsv, &d->par);
	}
	if (w > d->set.w_switch) {
		measured_rs(d, l->steady.x/d->i_dc);
		/* d(psi)/dt = induced = rr*i - (alpha - j*w)*psi */
		psi = im_div(im_sub(im_scale(d->i, d->par.rr), l->induced), im_vec(alpha, -w));
		im_obsv_start(&d->obsv, psi, d->i, w);
		im_obsv_process(&d->obsv, d->u2, d->i);
		bumpless(d);
		d->i_ref = d->obsv.idq;
		go(d, IM_FLUX);
	} else if (identify && !turns) {
		im_ident_init(&d->ident, d->inv.ts, d->base.omega, fminf(1.0f, d->set.i_max));
		go(d, IM_IDENT);
	} else if (d->brakes > 0 && (!turns || d->brakes >= d->set.n_brakes)) {
		im_obsv_start(&d->obsv, im_vec(im_magnetizing_flux(&d->par, d->i_dc), 0.0f), d->i, 0.0f);
		go_imposed(d);
	} else {
		im_obsv_start(&d->obsv, im_vec(turns ? 0.0f : im_magnetizing_flux(&d->par, d->i_dc), 0.0f), d->i, 0.0f);
		go(d, IM_BRAKE);
		d->brakes++;
		d->t_state = d->set.t_brake + d->set.k_brake*w*w;
	}
}

static void sequence(IM_DRIVE *d, const IM_DRIVE_INPUT *in)
{
	const IM_SETTINGS *s = &d->set;
	const float udc_nom = IM_SQRT2*d->plate.u_nom;
	const int powered = d->state != IM_OFF && d->state != IM_PAUSE && d->state != IM_FAULT;
	IM_PAR p;

	if (d->state == IM_FAULT)
		return;
	if (powered && im_abs(d->i)*d->base.i > d->inv.i_trip) {
		go_fault(d, IM_FAULT_CURRENT);
		return;
	}
	if (in->u_dc > d->inv.udc_max) {
		go_fault(d, IM_FAULT_VOLTAGE);
		return;
	}
	d->t += d->inv.ts;
	if (!in->run) {
		if (powered)
			go_without_pwm(d, IM_OFF);
		d->state = IM_OFF;
		d->tries = 0;
		return;
	}
	if (powered && in->u_dc < s->udc_low*udc_nom) {
		go_without_pwm(d, IM_PAUSE);
		return;
	}

	switch (d->state) {
	case IM_OFF:
	case IM_PAUSE:
		if (d->t >= d->t_state && in->u_dc > s->udc_back*udc_nom)
			go_listen(d, 0);
		break;
	case IM_LISTEN:
		if (im_listen_process(&d->listen, d->u2, d->i))
			after_listen(d, in->identify && d->identified == 0);
		break;
	case IM_IDENT:
		if (d->ident.phase == IM_IDENT_DONE) {
			p = d->par;
			im_ident_result(&d->ident, &p, s->psi_ref);
			if (im_par_plausible(&p))
				im_drive_set_par(d, &p);
			else
				d->identified = -1;
			go_without_pwm(d, IM_PAUSE);
		} else if (d->ident.phase == IM_IDENT_MOVED) {
			/* the wind turns the fan: brake, and start with the values of a standard motor */
			go_without_pwm(d, IM_PAUSE);
			d->identified = -1;
		}
		break;
	case IM_FLUX:
		if (d->t > 0.05f && d->obsv.psi > 0.9f*s->psi_ref)
			go_closed(d);
		else if (d->t > s->t_flux) {
			d->tries++;
			go_without_pwm(d, IM_PAUSE);
		}
		break;
	case IM_BRAKE:
		if (d->t > d->t_state - T_MEASURE_RS) {
			d->u_sum += d->u2.x;
			d->n_sum++;
		}
		if (d->t >= d->t_state) {
			measured_rs(d, d->u_sum/(float)d->n_sum/s->i_brake);
			if (d->w_seen != 0.0f)
				go_listen(d, 1);
			else
				go_imposed(d);
		}
		break;
	case IM_IMPOSED:
		if (d->w_imposed >= s->w_switch) {
			bumpless(d);
			go_closed(d);
		}
		break;
	case IM_CLOSED:
		if (d->obsv.omega_r < 0.5f*s->w_switch || d->obsv.psi < 0.5f*d->psi_ref)
			d->t_lost += d->inv.ts;
		else
			d->t_lost = 0.0f;
		if (d->t > 5.0f)
			d->tries = 0;
		if (d->t_lost > s->t_lost) {
			d->tries++;
			go_without_pwm(d, IM_PAUSE);
		}
		break;
	default:
		break;
	}
	if (d->tries > s->n_tries)
		go_fault(d, IM_FAULT_START);
}

/* speed, flux and limits: current in the frame of the flux */
static void closed_loop(IM_DRIVE *d, float n_ref)
{
	const IM_SETTINGS *s = &d->set;
	const IM_OBSV *o = &d->obsv;
	const float ts = d->inv.ts;
	const float goal = fmaxf(n_ref/d->base.n, s->w_switch);
	float id, iq, iq_lim, low, e, dw;

	/* flux: as much as the voltage allows */
	d->psi_max = im_limit(d->psi_max + 3.0f*ts*(d->u_lim*s->u_margin - im_abs(d->u1)), 0.3f, s->psi_ref);
	d->psi_ref += im_limit(d->psi_max - d->psi_ref, -2.0f*ts, 2.0f*ts);
	e = d->psi_ref - o->psi;
	d->psi_int = im_limit(d->psi_int + ts*s->ki_psi*e, 0.0f, 1.0f);
	id = im_limit(d->psi_int + s->kp_psi*e, 0.0f, 1.0f);

	/* speed; while it slows down only a small power may go back to the DC link */
	e = d->w_ref - o->omega_r;
	iq = s->kp_w*e + d->w_int;
	low = -fminf(s->p_brake/fmaxf(fabsf(o->omega_r)*o->psi, 0.001f), 0.1f);
	iq_lim = im_limit(iq, low, sqrtf(fmaxf(s->i_max*s->i_max - id*id, 0.01f)));
	d->w_int += ts*(s->ki_w*e + 20.0f*(iq_lim - iq));

	/* the ramp waits while the current is at its limit */
	dw = im_limit(goal - d->w_ref, -s->ramp*ts, s->ramp*ts);
	if ((iq <= iq_lim || dw < 0.0f) && (iq >= iq_lim || dw > 0.0f))
		d->w_ref += dw;
	d->i_ref = im_vec(id, iq_lim);
}

/* voltage of the next period, from the regulators of the current in a frame with the angle and speed given */
static IM_VEC current_loop(IM_DRIVE *d, float angle, float speed, IM_VEC i, IM_VEC forward)
{
	const float wc = IM_2PI*d->set.f_current;
	const float kp = wc*d->par.lsigma/d->base.omega;
	const float ki = wc*kp/6.0f;
	const IM_VEC e = im_sub(d->i_ref, i);
	const IM_VEC u = im_add(im_add(im_scale(e, kp), d->i_int), forward);
	const float a = im_abs(u);
	const IM_VEC v = a > d->u_lim ? im_scale(u, d->u_lim/a) : u;

	d->i_int = im_add(d->i_int, im_scale(im_add(im_scale(e, ki), im_scale(im_sub(v, u), wc)), d->inv.ts));
	/* the voltage is applied from the next sample for one period: its middle comes 1.5 periods after this sample */
	return im_mul(v, im_unit(angle + 1.5f*speed*d->base.omega*d->inv.ts));
}

/* duty cycles: voltage, compensation of the inverter, common mode in the middle */
static void modulate(IM_DRIVE *d, IM_VEC u, float u_dc)
{
	const float zero = d->inv.i_zero/d->base.i;
	const float k = d->base.u/fmaxf(u_dc, 1.0f);
	float a[3], i[3], high, low;
	int j;

	a[0] = u.x;
	a[1] = -0.5f*u.x + 0.5f*IM_SQRT3*u.y;
	a[2] = -a[0] - a[1];
	i[0] = d->i.x;
	i[1] = -0.5f*d->i.x + 0.5f*IM_SQRT3*d->i.y;
	i[2] = -i[0] - i[1];
	for (j = 0; j < 3; j++)
		a[j] += d->par.u_err*im_limit(i[j]/zero, -1.0f, 1.0f);
	high = fmaxf(a[0], fmaxf(a[1], a[2]));
	low = fminf(a[0], fminf(a[1], a[2]));
	for (j = 0; j < 3; j++)
		d->duty[j] = im_limit(0.5f + k*(a[j] - 0.5f*(high + low)), 0.0f, 1.0f);
}

void im_drive_process(IM_DRIVE *d, const IM_DRIVE_INPUT *in)
{
	const IM_SETTINGS *s = &d->set;
	IM_OBSV *o = &d->obsv;
	const IM_VEC zero = im_vec(0.0f, 0.0f);
	IM_VEC forward, u;
	float r;

	if (d->fault != IM_FAULT_NONE) {
		d->state = IM_FAULT;
		d->pwm_on = 0;
		return;
	}
	d->i.x = (2.0f*in->i_u - in->i_v - in->i_w)/(3.0f*d->base.i);
	d->i.y = (in->i_v - in->i_w)/(IM_SQRT3*d->base.i);
	d->u_lim = in->u_dc/(IM_SQRT3*d->base.u);

	if (d->state >= IM_FLUX && d->state <= IM_CLOSED)
		im_obsv_process(o, d->u2, d->i);
	sequence(d, in);

	u = zero;
	d->pwm_on = 1;
	switch (d->state) {
	case IM_LISTEN:
		d->i_ref = im_vec(d->i_old.x + (d->i_dc - d->i_old.x)*fminf(d->t/T_RAMP_LISTEN, 1.0f), 0.0f);
		u = current_loop(d, 0.0f, 0.0f, d->i, zero);
		break;
	case IM_IDENT:
		d->i_ref = im_vec(im_ident_process(&d->ident, d->u2, d->i), 0.0f);
		u = current_loop(d, 0.0f, 0.0f, d->i, zero);
		break;
	case IM_BRAKE:
		d->i_ref = im_vec(s->i_brake, 0.0f);
		u = current_loop(d, 0.0f, 0.0f, d->i, zero);
		break;
	case IM_IMPOSED:
		d->w_imposed = fminf(d->w_imposed + s->a_start*d->inv.ts, s->w_switch);
		d->angle = im_wrap(d->angle + d->w_imposed*d->base.omega*d->inv.ts);
		d->i_ref = im_vec(s->i_start, 0.0f);
		u = current_loop(d, d->angle, d->w_imposed, im_mulc(d->i, im_unit(d->angle)), zero);
		break;
	case IM_FLUX:
	case IM_CLOSED:
		if (d->state == IM_CLOSED)
			closed_loop(d, in->n_ref);
		else {
			r = fminf(d->t/T_RAMP_FLUX, 1.0f);
			d->i_ref = im_add(im_scale(d->i_old, 1.0f - r), im_vec(s->i_flux*r, 0.0f));
		}
		forward = im_vec(-o->omega_s*d->par.lsigma*o->idq.y, o->omega_s*(d->par.lsigma*o->idq.x + o->psi));
		u = current_loop(d, o->theta, o->omega_s, o->idq, forward);
		break;
	default:
		d->pwm_on = 0;
		d->i_int = zero;
		break;
	}
	if (d->pwm_on)
		modulate(d, u, in->u_dc);
	else
		d->duty[0] = d->duty[1] = d->duty[2] = 0.5f;
	d->u2 = d->u1;
	d->u1 = u;

	d->n_hat = d->state == IM_CLOSED || d->state == IM_FLUX ? o->omega_r*d->base.n : 0.0f;
	d->torque_hat = d->state == IM_CLOSED ? o->psi*o->idq.y*d->base.torque : 0.0f;
}
