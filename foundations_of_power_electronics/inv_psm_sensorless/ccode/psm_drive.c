/*
 * SPDX-License-Identifier: MIT
 * Sensorless drive of a permanent magnet synchronous machine: see psm_drive.h.
 */
#include <psm_drive.h>

#define T_PAUSE			0.05f	/* [s] inverter off before a new start */
#define T_VOLTAGE		0.01f	/* [s] filter of the available voltage: the ripple of the DC link is not followed */
#define D_RATE			10.0f	/* [pu/s] largest change of the current along d */
/* LISTEN */
#define T_SHORT			0.5e-3f	/* [s] short circuit at the beginning, at most */
#define I_SHORT			0.15f	/* [pu] current that ends the short circuit */
#define SMALL_LISTEN	0.75f	/* times w_2: with a smaller back-EMF the injection finds the rotor, whatever its speed */
/* start with an imposed current */
#define T_RAMP			0.2f	/* [s] rise of the imposed current */
#define TURN_ALIGN		0.4f	/* share of t_align in which the axis of the current turns */
#define STILL_ALIGN		0.2f	/* share of t_align without swinging: the rotor is still, mean of voltage and current for rs */
#define ANGLE_ALIGN		(PSM_2PI/3.0f)	/* [rad] turned by the axis, so that no rotor can rest against it */
#define W_STILL			0.01f	/* [pu] */
#define ANGLE_AHEAD		0.5f	/* [rad] the imposed current starts ahead of a rotor that turns: half of its torque from the first moment */
#define TOL_FLUX		0.25f	/* the loop closes when the observer has found flux, speed [pu] and angle [rad] with these tolerances */
#define TOL_SPEED		0.03f
#define TOL_ANGLE		0.05f
/* start with the injection */
#define T_FIND			0.2f	/* [s] to find the axis of the magnets, and the speed if the rotor turns slowly */
#define TRAVEL			0.5f	/* [rad] the rotor must turn by this angle to tell north from south */
#define W_FLUX			0.01f	/* [pu] changes of the speed smaller than this tell nothing about the flux */
#define MEAN_FLUX		0.025f	/* weight of the mean back-EMF, which has the errors of the resistance and of the inverter */
#define T_PUSH			0.25f	/* share of t_align after which the torque that turns the rotor becomes larger */
#define SLOW_INJECT		0.1f	/* bandwidth of the current regulators while the injection is on, over its frequency */
/* observer of the library: the values that are not among the settings */
#define DELAY_BEMF		2.0f	/* samples from the flux to the angle: its phase compensation */
#define F_BEMF			20.0f	/* [Hz] filter of the speed that decides whether the injection is on */
#define ANGLE_BEMF		0.3f	/* [rad] where its search of the axis begins: not at 0, where a rotor may be across the axis */

void psm_settings_default(PSM_SETTINGS *s, float t_mech, float omega_b)
{
	s->ramp = fminf(0.1f, 0.4f/t_mech);
	s->i_max = 1.3f;
	s->i_weak = 1.0f;

	s->injection = 1;
	s->observer = 0;
	s->i_start = 1.0f;
	s->t_align = 1.5f*sqrtf(t_mech);
	s->a_start = 0.15f/t_mech;
	s->k_theta = 0.9f*sqrtf(t_mech/(omega_b*s->i_start));
	s->w_release = 0.15f;
	s->w_hold = 0.2f;
	s->w_low = 0.1f;

	s->u_inject = 0.4f;
	s->f_inject = 500.0f;
	s->i_push = 0.5f;
	s->w_1 = 0.1f;
	s->w_2 = 0.2f;

	s->f_current = 200.0f;
	s->kp_w = 2.0f*t_mech;
	s->ki_w = t_mech;
	s->f_speed = 2.5f;
	s->ki_weak = 20.0f;
	s->u_margin = 0.95f;

	s->w_i = 628.3f;
	s->w_chi = 30.0f;
	s->w_gamma = 60.0f;
	s->k_psi = 0.2f;
	s->w_emf = 10.0f;
	s->w_follow = 10.0f;
	s->w_saliency = 60.0f;

	s->fb_p = 0.2f;
	s->fb_comp = 1.0f;
	s->w_pll = omega_b;

	s->quality = 0.9f;
	s->w_min = 0.04f;
	s->t_brake = 5.0f*t_mech;
	s->t_lost = 0.3f;
	s->n_tries = 5;
}

static void go(PSM_DRIVE *d, int state)
{
	d->state = state;
	d->t = 0.0f;
	d->t_lost = 0.0f;
	d->t_good = 0.0f;
}

static void go_fault(PSM_DRIVE *d, int fault)
{
	d->fault = fault;
	go(d, PSM_FAULT);
}

static void try_again(PSM_DRIVE *d)
{
	d->tries++;
	go(d, PSM_PAUSE);
}

static void init_library(PSM_DRIVE *d)
{
	const PSM_SETTINGS *s = &d->set;
	const PSM_PAR *p = &d->par;
	const float ts = d->inv.ts;
	const float p1 = expf(-s->w_pll*ts);
	const float p2 = expf(-4.0f*s->w_pll*ts);

	bemf_obsv_ipm_init(&d->bemf, s->fb_p, 0.0f, s->fb_p, 0.0f, d->base.omega, 1.0f, p->rs, p->ld, p->lq, p->psi_m,
		(1.0f - p1)*(1.0f - p2)/ts, 2.0f - p1 - p2, DELAY_BEMF*d->h, s->fb_comp, F_BEMF, s->u_inject, s->f_inject, s->w_saliency, s->w_1, s->w_2,
		s->i_push);
	bemf_obsv_ipm_ts(&d->bemf, ts);
}

void psm_drive_init(PSM_DRIVE *d, const PSM_DATA *data, const PSM_INVERTER *inv, const PSM_SETTINGS *set)
{
	const PSM_VEC zero = psm_vec(0.0f, 0.0f);

	d->data = *data;
	d->inv = *inv;
	d->set = *set;
	d->set.injection = set->injection || set->observer;
	d->state = PSM_OFF;
	d->tries = d->n_sum = d->n_listen = d->pwm_on = 0;
	d->t = d->t_lost = d->t_good = d->w_seen = d->psi_seen = 0.0f;
	d->w_ref = d->w = d->w_hat = d->w_imposed = d->angle = d->angle_i = d->w_emf = d->w_int = d->id_weak = d->u_hf = d->u_hf1 = 0.0f;
	d->travel = d->n_push = d->mean_w = d->mean_e = d->mean_ww = d->mean_we = 0.0f;
	d->u_mean = d->u_lim = d->n_hat = d->torque_hat = 0.0f;
	d->u_sum = d->i_sum = d->i_ref = d->i_int = d->i = d->i1 = d->u1 = d->u2 = zero;
	d->duty[0] = d->duty[1] = d->duty[2] = 0.5f;

	d->fault = psm_data_check(data);
	if (d->fault != PSM_FAULT_NONE) {
		d->state = PSM_FAULT;
		return;
	}
	psm_base_init(&d->base, data);
	psm_par_init(&d->par, &d->base, data);
	d->h = inv->ts*d->base.omega;
	d->par.rs += inv->r_on*d->base.i/d->base.u;
	d->set.i_max = fminf(d->set.i_max, inv->i_max/d->base.i);
	d->set.i_weak = fminf(d->set.i_weak, 0.95f*d->set.i_max);
	d->set.i_start = fminf(d->set.i_start, d->set.i_max);
	d->set.i_push = fminf(d->set.i_push, d->set.i_max);
	psm_listen_init(&d->listen, inv->ts, d->base.omega, d->set.injection ? SMALL_LISTEN*d->set.w_2 : 0.0f);
	psm_inject_init(&d->inject, &d->par, d->set.u_inject, d->set.f_inject, inv->ts, d->base.omega);
	psm_obsv_init(&d->obsv, inv->ts, d->base.omega);
	init_library(d);
}

/* ------------------------------------------------------------------------------------------------------------- sequence */

/* voltages that the regulators of the current add to the rest, in a frame at the given angle with the speed w */
static PSM_VEC decoupling(const PSM_DRIVE *d, PSM_VEC i, float w, float flux)
{
	return psm_vec(-w*d->par.lq*i.y, w*(d->par.ld*i.x + flux));
}

/* the integrators take the voltage of now, so that a change of frame makes no step */
static void bumpless(PSM_DRIVE *d, float angle, PSM_VEC forward)
{
	d->i_int = psm_sub(psm_mulc(d->u1, psm_unit(angle)), forward);
}

/* in the frame of the observer, without the injection */
static PSM_VEC mean_current(const PSM_DRIVE *d)
{
	const float x = d->inject.level;

	return psm_add(psm_scale(d->obsv.idq, 1.0f - x), psm_scale(d->inject.mean, x));
}

static void start_observer(PSM_DRIVE *d, float angle, float w)
{
	const PSM_SETTINGS *s = &d->set;
	PSM_GAINS g;

	psm_gains_init(&g, &d->par, d->base.omega, s->w_i, s->w_chi, s->w_gamma, s->k_psi, s->w_emf, s->injection ? s->w_saliency : s->w_follow);
	psm_obsv_start(&d->obsv, &d->par, &g, angle, w, d->i);
	psm_inject_start(&d->inject, d->i);
	d->u_hf = d->u_hf1 = 0.0f;
	d->w = d->w_hat = w;
}

/* the observer of the library has its own way to see if the rotor turns; LISTEN has done it already, so it starts from the state after that:
 * BEMF_OBSV_IPM_RUN with this angle and this speed, or BEMF_OBSV_IPM_FIND, the search of the axis */
static void start_library(PSM_DRIVE *d, float angle, float w, int start_state)
{
	BEMF_OBSV_IPM *b = &d->bemf;
	const PSM_VEC psi = psm_scale(psm_unit(angle), d->par.psi_m);

	bemf_obsv_ipm_reset(b);
	b->start_state = start_state;
	b->motorc_psi_m_norm = d->par.psi_m;
	b->theta_hat = angle;
	b->omega_hat = b->omega_hat_flt = w;
	b->psi_r_alpha_hat = b->psi_r_alpha_hat_hat = psi.x;
	b->psi_r_beta_hat = b->psi_r_beta_hat_hat = psi.y;
	b->psi_lq_alpha_hat = d->par.lq*d->i.x;
	b->psi_lq_beta_hat = d->par.lq*d->i.y;
	b->psi_s_alpha_hat = psi.x + b->psi_lq_alpha_hat;
	b->psi_s_beta_hat = psi.y + b->psi_lq_beta_hat;
}

static void go_listen(PSM_DRIVE *d)
{
	d->i_ref = d->i_int = psm_vec(0.0f, 0.0f);
	d->n_listen = 0;
	d->u_hf = d->u_hf1 = 0.0f;
	psm_listen_start(&d->listen, d->par.rs, d->par.lq, d->i);
	go(d, PSM_LISTEN);
}

static void go_closed(PSM_DRIVE *d)
{
	const PSM_OBSV *o = &d->obsv;
	const PSM_VEC i = mean_current(d);
	PSM_VEC forward = decoupling(d, i, o->omega, d->par.psi_m);

	forward.x += d->u_hf1;
	bumpless(d, o->theta, forward);
	d->i_ref = i;
	d->w_int = i.y;
	d->w_ref = d->w;
	d->u_mean = d->u_lim;
	/* current against the magnets that this speed needs already without load */
	d->id_weak = psm_limit((d->u_lim*d->set.u_margin/fmaxf(fabsf(o->omega), 0.01f) - d->par.psi_m)/d->par.ld, -d->set.i_weak, 0.0f);
	go(d, PSM_CLOSED);
}

static void go_brake(PSM_DRIVE *d)
{
	bumpless(d, d->obsv.theta, decoupling(d, d->obsv.idq, d->obsv.omega, d->par.psi_m));
	d->i_ref = d->obsv.idq;
	go(d, PSM_BRAKE);
}

/* imposed current on the axis at the given angle, that turns with the speed w */
static void go_imposed(PSM_DRIVE *d, float angle, float w, int state)
{
	const PSM_VEC i = psm_mulc(d->i, psm_unit(angle));

	d->angle = d->angle_i = angle;
	d->w_imposed = w;
	d->i_ref = i;
	bumpless(d, angle, decoupling(d, i, w, 0.0f));
	d->u_sum = d->i_sum = psm_vec(0.0f, 0.0f);
	d->n_sum = 0;
	go(d, state);
}

static void go_inject(PSM_DRIVE *d)
{
	start_observer(d, 0.0f, 0.0f);
	if (d->set.observer)
		start_library(d, ANGLE_BEMF, 0.0f, BEMF_OBSV_IPM_FIND);
	d->i_ref = psm_vec(0.0f, 0.0f);
	bumpless(d, 0.0f, d->i_ref);
	d->travel = d->n_push = d->mean_w = d->mean_e = d->mean_ww = d->mean_we = 0.0f;
	go(d, PSM_INJECT);
}

/* end of LISTEN: the speed of the rotor decides the way */
static void after_listen(PSM_DRIVE *d)
{
	const PSM_LISTEN_T *l = &d->listen;
	const PSM_SETTINGS *s = &d->set;
	const int turns = l->quality > s->quality && fabsf(l->omega) > s->w_min;
	const float flux = psm_abs(l->flux);
	const float angle = atan2f(l->flux.y, l->flux.x);

	d->w_seen = turns ? l->omega : 0.0f;
	d->psi_seen = 0.0f;
	if (!turns) {
		if (s->injection)
			go_inject(d);
		else {
			start_observer(d, -ANGLE_ALIGN, 0.0f);
			go_imposed(d, -ANGLE_ALIGN, 0.0f, PSM_ALIGN);
		}
		return;
	}
	if (fabsf(l->omega) > 0.2f) {
		/* the flux of the magnets is known from the back-EMF; it falls by 10 % when they become 100 K warmer */
		d->psi_seen = flux;
		if (flux < 0.6f || flux > 1.4f) {
			go_fault(d, PSM_FAULT_MACHINE);
			return;
		}
		d->par.psi_m = psm_limit(flux, 0.8f, 1.05f);
	}
	start_observer(d, angle, l->omega);
	if (s->observer)
		start_library(d, angle, l->omega, BEMF_OBSV_IPM_RUN);
	if (s->injection || l->omega > s->w_release)
		go_closed(d);
	else if (l->omega < -s->w_low)
		go_brake(d);
	else
		go_imposed(d, angle + ANGLE_AHEAD, l->omega, PSM_IMPOSED);
}

/* ALIGN ends when the rotor does not swing any more: its magnets are on the axis of the phase u, and the voltage gives the resistance,
 * which changes with the temperature */
static void align(PSM_DRIVE *d)
{
	const PSM_SETTINGS *s = &d->set;
	float i, rs;

	if (d->t < TURN_ALIGN*s->t_align || fabsf(d->w_hat) > W_STILL) {
		d->u_sum = d->i_sum = psm_vec(0.0f, 0.0f);
		d->n_sum = 0;
		if (d->t > 3.0f*s->t_align)
			try_again(d);
		return;
	}
	d->u_sum = psm_add(d->u_sum, d->u2);
	d->i_sum = psm_add(d->i_sum, d->i);
	d->n_sum++;
	if ((float)d->n_sum*d->inv.ts < STILL_ALIGN*s->t_align)
		return;
	i = psm_abs(d->i_sum)/(float)d->n_sum;
	rs = psm_abs(d->u_sum)/fmaxf(psm_abs(d->i_sum), 0.01f);
	if (fabsf(i - s->i_start) > 0.3f*s->i_start || rs < 0.3f*d->par.rs || rs > 3.0f*d->par.rs) {
		go_fault(d, PSM_FAULT_MACHINE);
		return;
	}
	d->par.rs = d->obsv.par.rs = rs;
	go(d, PSM_IMPOSED);
}

/* IMPOSED ends when the observer, which follows the back-EMF from w_release on, has found the same speed, the flux and the angle */
static void handover(PSM_DRIVE *d)
{
	const PSM_SETTINGS *s = &d->set;
	const PSM_OBSV *o = &d->obsv;
	const float flux = d->par.psi_m + (d->par.ld - d->par.lq)*o->idq.x;		/* that the rotor must have with this current */

	if (d->w_imposed < s->w_release)
		return;
	if (fabsf(o->psi - flux) < TOL_FLUX && fabsf(o->omega - d->w_imposed) < TOL_SPEED && fabsf(o->delta) < TOL_ANGLE)
		d->t_good += d->inv.ts;
	else
		d->t_good = 0.0f;
	if (d->w_imposed >= s->w_hold)
		d->t_lost += d->inv.ts;
	if (d->t_good > s->t_lost)
		go_closed(d);
	else if (d->t_lost > s->t_align)
		try_again(d);
}

/* INJECT: north and south of the magnets look the same to the injection, not to the back-EMF: along q it is +flux*speed if the frame is on
 * the north, -flux*speed if it is on the south. A current along q moves the rotor, if the load does not. The slope of a straight line
 * through the samples of speed and back-EMF is the flux with its sign; the constant takes the errors of resistance and inverter */
static void find_magnets(PSM_DRIVE *d)
{
	const PSM_SETTINGS *s = &d->set;
	const PSM_PAR *p = &d->par;
	PSM_OBSV *o = &d->obsv;
	const float t = d->t - T_FIND;
	const float w = o->omega;
	/* back-EMF of the period that ends at this sample */
	const PSM_VEC drop = psm_add(psm_scale(psm_add(d->i, d->i1), 0.5f*p->rs), psm_scale(psm_sub(d->i, d->i1), p->lq/d->h));
	const float e = psm_mulc(psm_sub(d->u2, drop), psm_unit(o->theta)).y;
	float k, flux;

	if (t < 0.0f)
		return;
	d->i_ref.y = fminf(s->i_push*fmaxf(t/(T_PUSH*s->t_align), 1.0f), s->i_max);		/* more if the friction holds the rotor */
	d->travel += o->omega_0*d->h;
	d->n_push += 1.0f;
	k = 1.0f/d->n_push;
	d->mean_w += k*(w - d->mean_w);
	d->mean_e += k*(e - d->mean_e);
	d->mean_ww += k*(w*w - d->mean_ww);
	d->mean_we += k*(w*e - d->mean_we);
	k = 1.0f - MEAN_FLUX;
	flux = (d->mean_we - k*d->mean_w*d->mean_e)/(d->mean_ww - k*d->mean_w*d->mean_w + W_FLUX*W_FLUX);
	if (fabsf(d->travel) < TRAVEL || fabsf(flux) < 0.5f*p->psi_m) {
		if (t > s->t_align)
			try_again(d);
		return;
	}
	if (flux < 0.0f) {
		const PSM_GAINS g = o->gain;

		psm_obsv_start(o, &d->par, &g, o->theta + PSM_PI, d->w, d->i);
		psm_inject_turn(&d->inject);
		d->u_hf = -d->u_hf;
		d->u_hf1 = -d->u_hf1;
	}
	go_closed(d);
}

/* INJECT with the observer of the library, which finds axis and north by itself: it says which current it wants to move the rotor, and when it
 * has finished */
static void follow(PSM_DRIVE *d)
{
	const PSM_SETTINGS *s = &d->set;
	const float t = d->t - T_FIND;

	d->i_ref.y = fminf(d->bemf.i_q_start*fmaxf(t/(T_PUSH*s->t_align), 1.0f), s->i_max);		/* more if the friction holds the rotor */
	if (d->bemf.start_state == BEMF_OBSV_IPM_RUN)
		go_closed(d);
	else if (t > s->t_align)
		try_again(d);
}

static void sequence(PSM_DRIVE *d, const PSM_DRIVE_INPUT *in)
{
	const PSM_SETTINGS *s = &d->set;
	const PSM_OBSV *o = &d->obsv;
	const int powered = d->state != PSM_OFF && d->state != PSM_PAUSE && d->state != PSM_FAULT;
	int lost;

	if (d->state == PSM_FAULT)
		return;
	if (powered && psm_abs(d->i)*d->base.i > d->inv.i_trip) {
		go_fault(d, PSM_FAULT_CURRENT);
		return;
	}
	if (in->u_dc > d->inv.udc_max) {
		go_fault(d, PSM_FAULT_VOLTAGE);
		return;
	}
	d->t += d->inv.ts;
	if (!in->run) {
		if (powered)
			go(d, PSM_OFF);
		d->state = PSM_OFF;
		d->tries = 0;
		return;
	}
	if (powered && in->u_dc < d->inv.udc_low) {
		go(d, PSM_PAUSE);
		return;
	}

	switch (d->state) {
	case PSM_OFF:
	case PSM_PAUSE:
		if (d->t >= T_PAUSE && in->u_dc > d->inv.udc_back)
			go_listen(d);
		break;
	case PSM_LISTEN:
		if (psm_listen_process(&d->listen, d->u2, d->i))
			after_listen(d);
		break;
	case PSM_BRAKE:
		if (d->w > -s->w_low)
			go_imposed(d, o->theta + ANGLE_AHEAD, o->omega, PSM_IMPOSED);
		else if (d->t > s->t_brake)
			try_again(d);
		break;
	case PSM_ALIGN:
		align(d);
		break;
	case PSM_IMPOSED:
		handover(d);
		break;
	case PSM_INJECT:
		if (s->observer)
			follow(d);
		else
			find_magnets(d);
		break;
	case PSM_CLOSED:
		/* the back-EMF is too small: the rotor is not where the observer thinks. At low speed there is only the injection to see it */
		lost = s->injection ? fabsf(d->w) > s->w_2 && o->psi < 0.5f*d->par.psi_m : d->w < 0.5f*s->w_low || o->psi < 0.5f*d->par.psi_m;
		d->t_lost = lost ? d->t_lost + d->inv.ts : 0.0f;
		if (d->t > 5.0f)
			d->tries = 0;
		if (d->t_lost > s->t_lost)
			try_again(d);
		break;
	default:
		break;
	}
	if (d->tries > s->n_tries)
		go_fault(d, PSM_FAULT_START);
}

/* ----------------------------------------------------------------------------------------------------------- references */

/* current along q that may brake the rotor: what comes back from the shaft is lost in the resistance, apart from p_back */
static float braking_current(const PSM_DRIVE *d, float i2)
{
	const PSM_PAR *p = &d->par;
	const float flux = p->psi_m + (p->ld - p->lq)*d->i_ref.x;

	return (d->inv.p_back/d->base.power + p->rs*i2)/fmaxf(fabsf(d->w)*flux, 0.001f);
}

/* the same when nobody takes the power: the DC link stays below udc_top */
static float full_link(const PSM_DRIVE *d, float u_dc)
{
	return fmaxf(d->set.i_max*(d->inv.udc_top - u_dc)/d->inv.udc_span, 0.0f);
}

/* speed and limits: current in the frame of the magnets */
static void closed_loop(PSM_DRIVE *d, float n_ref, float u_dc)
{
	const PSM_SETTINGS *s = &d->set;
	const PSM_PAR *p = &d->par;
	const float ts = d->inv.ts;
	const float goal = s->injection ? n_ref/d->base.n : fmaxf(n_ref/d->base.n, s->w_low);
	const float i2 = psm_abs2(d->i_ref);
	float id, iq, iq_lim, low, high, drive, brake, flux, x, e, dw;

	/* along d: smallest current for the torque, more against the magnets if the voltage is not enough */
	d->u_mean += ts/T_VOLTAGE*(d->u_lim - d->u_mean);
	d->id_weak = psm_limit(d->id_weak + s->ki_weak*ts*(d->u_mean*s->u_margin - psm_abs(d->u1)), -s->i_weak, 0.0f);
	id = fmaxf(psm_mtpa(p, d->i_ref.y) + d->id_weak, -s->i_weak);
	id = d->i_ref.x + psm_limit(id - d->i_ref.x, -D_RATE*ts, D_RATE*ts);

	/* largest currents along q that drive the rotor in its direction and that brake it: inverter, voltage, DC link */
	drive = sqrtf(fmaxf(s->i_max*s->i_max - id*id, 0.01f));
	flux = (d->u_mean - p->rs*sqrtf(i2))/fmaxf(fabsf(d->w), 0.01f);
	x = p->psi_m + p->ld*id;
	drive = fminf(drive, sqrtf(fmaxf(flux*flux - x*x, 0.0f))/p->lq);
	brake = fminf(fminf(braking_current(d, i2), full_link(d, u_dc)), drive);
	/* source missing: less torque, then the rotor feeds the DC link and the control stays on */
	x = s->i_max*(u_dc - d->inv.udc_hold)/d->inv.udc_span;
	drive = fminf(drive, x);
	brake = fmaxf(brake, fminf(-x, 0.5f*s->i_max));
	drive = fmaxf(drive, -brake);
	low = d->w < 0.0f ? -drive : -brake;
	high = d->w < 0.0f ? brake : drive;

	/* speed */
	e = d->w_ref - d->w;
	iq = s->kp_w*e + d->w_int;
	iq_lim = psm_limit(iq, low, high);
	d->w_int += ts*(s->ki_w*e + 20.0f*(iq_lim - iq));

	/* the ramp waits while the current is at its limit */
	dw = psm_limit(goal - d->w_ref, -s->ramp*ts, s->ramp*ts);
	if ((iq <= iq_lim || dw < 0.0f) && (iq >= iq_lim || dw > 0.0f))
		d->w_ref += dw;
	d->i_ref = psm_vec(id, iq_lim);
}

/* BRAKE: torque against the rotor; if nothing can go back to the DC link, as much as the resistance of the stator can take */
static void brake(PSM_DRIVE *d, float u_dc)
{
	const float i = d->set.i_start;
	const float iq = fminf(fminf(braking_current(d, i*i), full_link(d, u_dc)), 0.9f*i);
	const float id = sqrtf(i*i - iq*iq);
	const PSM_VEC goal = psm_vec(fabsf(d->w)*(d->par.psi_m + d->par.ld*i) < 0.7f*d->u_lim ? id : -id, iq);
	const float step = D_RATE*d->inv.ts;

	d->i_ref.x += psm_limit(goal.x - d->i_ref.x, -step, step);
	d->i_ref.y += psm_limit(goal.y - d->i_ref.y, -step, step);
}

/* imposed current: its axis turns with w_imposed and is set back when the rotor is faster, which damps the swinging of the rotor */
static void impose(PSM_DRIVE *d)
{
	const PSM_SETTINGS *s = &d->set;
	const float step = d->inv.ts/T_RAMP;

	if (d->state == PSM_ALIGN)
		d->w_imposed = d->t < TURN_ALIGN*s->t_align ? ANGLE_ALIGN/(TURN_ALIGN*s->t_align*d->base.omega) : 0.0f;
	else
		d->w_imposed = fminf(d->w_imposed + s->a_start*d->inv.ts, s->w_hold);
	d->angle = psm_wrap(d->angle + d->w_imposed*d->h);
	d->i_ref.x += psm_limit(s->i_start - d->i_ref.x, -step, step);
	d->i_ref.y += psm_limit(0.0f - d->i_ref.y, -step, step);
}

/* ------------------------------------------------------------------------------------------------------------- voltages */

/* voltage of the next period, in the frame of the stator */
static PSM_VEC applied(PSM_DRIVE *d, PSM_VEC u, float angle, float speed, PSM_VEC *v)
{
	const float a = psm_abs(u);

	*v = a > d->u_lim ? psm_scale(u, d->u_lim/a) : u;
	/* the voltage is applied from the next sample for one period: its middle comes 1.5 periods after this sample */
	return psm_mul(*v, psm_unit(angle + 1.5f*speed*d->h));
}

/* regulators of the current, bandwidth f [Hz], in a frame at this angle with this speed */
static PSM_VEC current_loop(PSM_DRIVE *d, PSM_VEC i, PSM_VEC forward, float angle, float speed, float f)
{
	const float ts = d->inv.ts;
	const float wc = PSM_2PI*f;
	const PSM_VEC kp = psm_vec(wc*d->par.ld/d->base.omega, wc*d->par.lq/d->base.omega);
	const PSM_VEC e = psm_sub(d->i_ref, i);
	const PSM_VEC u = psm_vec(kp.x*e.x + d->i_int.x + forward.x, kp.y*e.y + d->i_int.y + forward.y);
	PSM_VEC v;
	const PSM_VEC out = applied(d, u, angle, speed, &v);

	d->i_int.x += ts*wc/6.0f*(kp.x*e.x + v.x - u.x);
	d->i_int.y += ts*wc/6.0f*(kp.y*e.y + v.y - u.y);
	return out;
}

/* LISTEN: the current must stay at zero although the back-EMF turns, or the rotor charges the DC link. First the inverter is a short
 * circuit for a moment: the current that starts gives the first estimate of the back-EMF. Then the integrator is a vector that
 * turns with it; the current across the vector corrects its speed. */
static PSM_VEC listen_loop(PSM_DRIVE *d)
{
	const float ts = d->inv.ts;
	const float wc = PSM_2PI*d->set.f_current;
	const float kp = wc*d->par.lq/d->base.omega;
	const int n_short = 2 + (int)(T_SHORT/ts + 0.5f);		/* the first two samples have no effect yet */
	const PSM_VEC e = d->i_int;
	PSM_VEC v;

	if (d->n_listen < n_short) {
		d->n_listen++;
		if (d->n_listen == n_short || (d->n_listen > 2 && psm_abs(d->i) > I_SHORT)) {
			d->i_int = psm_scale(d->i, -d->par.lq/((float)(d->n_listen - 2)*d->h));
			d->w_emf = 0.0f;
			d->n_listen = n_short;
		}
		return psm_vec(0.0f, 0.0f);
	}
	d->w_emf += ts*wc*kp*(e.y*d->i.x - e.x*d->i.y)/fmaxf(psm_abs2(e), 0.01f);
	d->i_int = psm_mul(psm_sub(e, psm_scale(d->i, 0.5f*ts*wc*kp)), psm_unit(d->w_emf*d->h));
	return applied(d, psm_sub(d->i_int, psm_scale(d->i, kp)), 0.0f, 0.0f, &v);
}

static PSM_VEC imposed_loop(PSM_DRIVE *d)
{
	const PSM_VEC i = psm_mulc(d->i, psm_unit(d->angle_i));

	return current_loop(d, i, decoupling(d, i, d->w_imposed, 0.0f), d->angle_i, d->w_imposed, d->set.f_current);
}

/* frame of the observer; with the injection the regulators are slower and see the current without it */
static PSM_VEC magnet_loop(PSM_DRIVE *d)
{
	const PSM_OBSV *o = &d->obsv;
	const float x = d->inject.level;
	const PSM_VEC i = mean_current(d);
	PSM_VEC forward = decoupling(d, i, o->omega, d->par.psi_m);

	forward.x += d->u_hf;
	return current_loop(d, i, forward, o->theta, o->omega, (1.0f - x)*d->set.f_current + x*SLOW_INJECT*d->set.f_inject);
}

/* duty cycles: voltage, compensation of the dead time, common mode in the middle */
static void modulate(PSM_DRIVE *d, PSM_VEC u, float u_dc)
{
	const float zero = d->inv.i_zero/d->base.i;
	const float k = d->base.u/fmaxf(u_dc, 1.0f);
	/* each phase loses the dead time once in a period of the carrier, against the current */
	const float lost = 0.5f*d->inv.t_dead/(d->inv.ts*k);
	float a[3], i[3], high, low;
	int j;

	a[0] = u.x;
	a[1] = -0.5f*u.x + 0.5f*PSM_SQRT3*u.y;
	a[2] = -a[0] - a[1];
	i[0] = d->i.x;
	i[1] = -0.5f*d->i.x + 0.5f*PSM_SQRT3*d->i.y;
	i[2] = -i[0] - i[1];
	for (j = 0; j < 3; j++)
		a[j] += lost*psm_limit(i[j]/zero, -1.0f, 1.0f);
	high = fmaxf(a[0], fmaxf(a[1], a[2]));
	low = fminf(a[0], fminf(a[1], a[2]));
	for (j = 0; j < 3; j++)
		d->duty[j] = psm_limit(0.5f + k*(a[j] - 0.5f*(high + low)), 1.0f - d->inv.m_max, d->inv.m_max);
}

/* ------------------------------------------------------------------------------------------------------------- the task */

/* the observer and, before it, the two other ways to know where the frame must go */
static void observe(PSM_DRIVE *d)
{
	const PSM_SETTINGS *s = &d->set;
	PSM_OBSV *o = &d->obsv;
	float ds = 0.0f, c = 1.0f;

	d->u_hf1 = d->u_hf;
	d->u_hf = 0.0f;
	if (d->state == PSM_INJECT || (d->state == PSM_CLOSED && s->injection)) {
		d->u_hf = psm_inject_process(&d->inject, d->i, psm_unit(o->theta_0), d->state == PSM_INJECT || fabsf(d->w) < 1.1f*s->w_2);
		ds = d->inject.delta;
		c = d->state == PSM_INJECT ? 0.0f : psm_limit((fabsf(d->w) - s->w_1)/(s->w_2 - s->w_1), 0.0f, 1.0f);
	} else if (d->state == PSM_ALIGN || d->state == PSM_IMPOSED) {
		d->angle_i = psm_wrap(d->angle - s->k_theta*(d->w_hat - d->w_imposed)*d->base.omega);
		ds = psm_wrap(d->angle_i - o->theta_0);
		c = d->w_imposed < s->w_release ? 0.0f : 1.0f;
	}
	psm_obsv_process(o, d->i, d->u1, ds, c);
	d->w += PSM_2PI*s->f_speed*d->inv.ts*(o->omega - d->w);
	d->w_hat += PSM_2PI*s->f_speed*d->inv.ts*(o->omega_hat - d->w_hat);
}

/* the observer of the library: its results take the place of those of psm_obsv and psm_inject */
static void observe_library(PSM_DRIVE *d)
{
	PSM_OBSV *o = &d->obsv;
	BEMF_OBSV_IPM *b = &d->bemf;
	const float w = bemf_obsv_ipm_process(b, d->u1.x, d->u1.y, d->i.x, d->i.y, 1.0f);
	const float angle = psm_wrap(b->theta_hat - w*d->h);		/* theta_hat is the angle at the next sample */

	d->u_hf1 = cosf(angle - o->theta) < 0.0f ? -d->u_hf : d->u_hf;		/* its frame may have turned by 180 degrees */
	d->u_hf = b->u_d_hf;
	d->inject.mean = psm_vec(b->i_d_hat, b->i_q_hat);
	d->inject.level = b->hf_level;
	o->theta = angle;
	o->omega = o->omega_hat = w;
	o->idq = psm_mulc(d->i, psm_unit(angle));
	o->psi = psm_abs(psm_vec(b->psi_r_alpha_hat, b->psi_r_beta_hat));
	d->w += PSM_2PI*d->set.f_speed*d->inv.ts*(w - d->w);
	d->w_hat = d->w;
}

void psm_drive_process(PSM_DRIVE *d, const PSM_DRIVE_INPUT *in)
{
	const PSM_OBSV *o = &d->obsv;
	PSM_VEC u = psm_vec(0.0f, 0.0f);
	int seen;

	if (d->fault != PSM_FAULT_NONE) {
		d->state = PSM_FAULT;
		d->pwm_on = 0;
		return;
	}
	d->i.x = (2.0f*in->i_u - in->i_v - in->i_w)/(3.0f*d->base.i);
	d->i.y = (in->i_v - in->i_w)/(PSM_SQRT3*d->base.i);
	/* circle inside the hexagon, without the smallest pulses and the compensation of the dead time */
	d->u_lim = (2.0f*d->inv.m_max - 1.0f - d->inv.t_dead/d->inv.ts)*in->u_dc/(PSM_SQRT3*d->base.u);

	if (d->state >= PSM_BRAKE && d->state <= PSM_CLOSED) {
		if (d->set.observer)
			observe_library(d);
		else
			observe(d);
	}
	sequence(d, in);

	d->pwm_on = 1;
	switch (d->state) {
	case PSM_LISTEN:
		u = listen_loop(d);
		break;
	case PSM_BRAKE:
		brake(d, in->u_dc);
		u = magnet_loop(d);
		break;
	case PSM_ALIGN:
	case PSM_IMPOSED:
		u = imposed_loop(d);
		impose(d);
		break;
	case PSM_CLOSED:
		closed_loop(d, in->n_ref, in->u_dc);
		u = magnet_loop(d);
		break;
	case PSM_INJECT:
		u = magnet_loop(d);
		break;
	default:
		d->pwm_on = 0;
		break;
	}
	if (d->pwm_on)
		modulate(d, u, in->u_dc);
	else
		d->duty[0] = d->duty[1] = d->duty[2] = 0.5f;
	d->i1 = d->i;
	d->u2 = d->u1;
	d->u1 = u;

	seen = d->state >= PSM_BRAKE && d->state <= PSM_CLOSED;
	d->n_hat = seen ? d->w*d->base.n : 0.0f;
	d->torque_hat = seen ? (d->par.psi_m + (d->par.ld - d->par.lq)*o->idq.x)*o->idq.y*d->base.torque : 0.0f;
}
