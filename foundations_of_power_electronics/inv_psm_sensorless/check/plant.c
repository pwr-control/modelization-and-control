/*
 * SPDX-License-Identifier: MIT
 * The circuit of inv_psm_sensorless.slx in C, around the C code of the control, for check_drive.py. One call is one run.
 *
 * Step 1 us, as in the model: PWM and TRGO of the block three_phase_pwm_modulator of the library (same formulas, dead time
 * included), bridge with ideal switches and diodes, machine with saliency in the frame of the magnets, turbine with the laws of
 * the block propeller, DC link with its source, which can fail. The TRGO starts the control; the duty cycles that it computes are
 * applied from the next TRGO. The control works in single precision, the rest in double precision.
 */
#include <math.h>
#include <stdlib.h>

#include "arm/trace.h"

typedef struct {
	double pp, rs, ld, lq, psi_m;		/* ohm, H, Vs; with the inductor between inverter and machine */
} motor_t;

typedef struct {
	double j, t_nom, w_nom, t_brk, t_c, w_brk, t_wind;		/* kg m2 with the machine, Nm, rad/s */
} load_t;

typedef struct {
	double u, r, l, vf, c, u0;			/* V, ohm, H, V, F, V at the start */
	double dip_from, dip_to;			/* s: the source fails: no current */
	int back;							/* 1: the current can go back; 0: diode in series */
} supply_t;

typedef struct {
	double f, tc, phase, dead, m_up, m_low;			/* modulator */
	double ron, vf, rd;								/* bridge */
	double noise, off_u, off_v, off_w, gain_u, lsb;	/* sensors [A] */
} bridge_t;

typedef struct {
	double w0, theta0;					/* electrical speed and angle at the start [rad/s], [rad] */
	double t_end, n_ref, t_ref2, n_ref2;
	double t_off, t_on;					/* the command of the start is missing between the two times [s] */
	double t_warm, warm_r, warm_psi;	/* from t_warm on: factors of the resistance and of the flux of the magnets */
	int seed, n_out;					/* a row every n_out samples of the control */
} run_t;

#define COLS 22

static double gauss(unsigned *s)
{
	double a, b;
	do {
		*s = *s*1664525u + 1013904223u;
		a = (*s >> 1)/2147483648.0;
	} while (a < 1e-9);
	*s = *s*1664525u + 1013904223u;
	b = (*s >> 1)/2147483648.0;
	return sqrt(-2*log(a))*cos(2*M_PI*b);
}

static double turbine_torque(const load_t *f, double w)
{
	const double x = w/(sqrt(2.0)*f->w_brk);
	return f->t_nom*(w/f->w_nom)*fabs(w/f->w_nom) - f->t_wind
		+ sqrt(2*exp(1.0))*(f->t_brk - f->t_c)*exp(-x*x)*x + f->t_c*tanh(w/(f->w_brk/10));
}

/* library block: MATLAB Functions ramp_up_down and trgo_gen */
static double ramp_up_down(double t, double phase, double period)
{
	const double x = sin(2*M_PI/period*t - phase - M_PI/2);
	return asin(x)/M_PI + 0.5;
}

static int trgo_gen(double tc, double f, double ramp)
{
	const double th = f*tc*2;
	return (ramp >= 0 && ramp <= th) || (ramp <= 1 && ramp >= 1 - th);
}

/* voltage of a leg to the negative pole; i: current out of the leg */
static double leg(const bridge_t *b, int upper, int lower, double i, double udc, int *high)
{
	*high = upper || (!lower && i < 0);
	if (upper)
		return udc - b->ron*i;
	if (lower)
		return -b->ron*i;
	if (i > 0)
		return -b->vf - b->rd*i;
	if (i < 0)
		return udc + b->vf - b->rd*i;
	*high = 0;
	return udc/2;
}

int trace_size(void)
{
	return (int)sizeof(trace_t);
}

/* Returns the number of rows, negative after a fault. trace: if not 0, room for all the samples, for check_arm.py */
int simulate(const motor_t *cold, const load_t *f, const supply_t *v, const bridge_t *b, const double *data, const double *inverter,
		const PSM_SETTINGS *settings, const run_t *r, int n_rows, double *out, double *info, trace_t *trace)
{
	static _Thread_local PSM_DRIVE d;
	motor_t m = *cold;
	const PSM_DATA pd = {(float)data[0], (float)data[1], (float)data[2], (float)data[3], (float)data[4], (float)data[5], (float)data[6]};
	PSM_INVERTER iv;
	PSM_DRIVE_INPUT in;
	const double h = b->tc;
	const long n = lround(r->t_end/h);
	double id = 0, iq = 0, w = r->w0, theta = r->theta0, udc = v->u0, il = 0, i_peak = 0, u_min = 1e9, u_max = 0, e_peak = 0;
	double duty[3] = {0.5, 0.5, 0.5}, loaded[3] = {0.5, 0.5, 0.5}, next[3] = {0.5, 0.5, 0.5};
	unsigned seed = (unsigned)r->seed*7919u + 1u;
	int on = 0, on_loaded = 0, on_next = 0, trgo_old = 1, row = 0, state = -1, changes = 0, calls = 0, k;
	long step;

	for (k = 0; k < (int)(sizeof iv/sizeof(float)); k++)
		((float *)&iv)[k] = (float)inverter[k];
	psm_drive_init(&d, &pd, &iv, settings);

	for (step = 0; step < n; step++) {
		const double t = step*h;
		const double y = ramp_up_down(t, b->phase, 1/b->f);
		const int trgo = trgo_gen(h, b->f, y);
		const double c = cos(theta), s = sin(theta);
		const double ia = id*c - iq*s, ib = id*s + iq*c;
		const double i[3] = {ia, -0.5*ia + 0.5*sqrt(3.0)*ib, -0.5*ia - 0.5*sqrt(3.0)*ib};
		double leg_v[3], us = 0, i_dc = 0, ua, ub, ud, uq, did, diq, te;
		int q;

		if (t >= r->t_warm) {
			m.rs = cold->rs*r->warm_r;
			m.psi_m = cold->psi_m*r->warm_psi;
		}
		i_peak = fmax(i_peak, hypot(id, iq));
		if (t > 0.001) {
			u_min = fmin(u_min, udc);
			u_max = fmax(u_max, udc);
		}

		if (trgo && !trgo_old) {			/* the task of the control */
			in.i_u = (float)(b->lsb*rint((i[0]*b->gain_u + b->off_u + b->noise*gauss(&seed))/b->lsb));
			in.i_v = (float)(b->lsb*rint((i[1] + b->off_v + b->noise*gauss(&seed))/b->lsb));
			in.i_w = (float)(b->lsb*rint((i[2] + b->off_w + b->noise*gauss(&seed))/b->lsb));
			in.u_dc = (float)udc;
			in.n_ref = (float)(t < r->t_ref2 ? r->n_ref : r->n_ref2);
			in.run = !(t >= r->t_off && t < r->t_on);
			for (k = 0; k < 3; k++)
				loaded[k] = next[k];
			on_loaded = on_next;
			if (trace && calls % TRACE_SAMPLES == 0)
				trace[calls/TRACE_SAMPLES].before = d;
			psm_drive_process(&d, &in);
			for (k = 0; k < 3; k++)
				next[k] = d.duty[k];
			on_next = d.pwm_on;
			if (trace) {
				const float x[TRACE_VALUES] = {in.i_u, in.i_v, in.i_w, in.u_dc, in.n_ref, (float)in.run, d.duty[0], d.duty[1], d.duty[2],
					(float)d.state};
				for (k = 0; k < TRACE_VALUES; k++)
					trace[calls/TRACE_SAMPLES].sample[calls % TRACE_SAMPLES][k] = x[k];
			}
			if (d.state != state && changes < 40) {
				info[6 + 2*changes] = t;
				info[7 + 2*changes++] = d.state;
				state = d.state;
			}
			if (calls++ % r->n_out == 0 && row < n_rows) {
				double *o = out + COLS*row++;
				const double e = remainder(d.obsv.theta - theta, 2*M_PI)*180/M_PI;
				const int seen = d.state >= PSM_BRAKE && d.state <= PSM_CLOSED;
				o[0] = t;
				o[1] = w/m.pp*30/M_PI;
				o[2] = d.n_hat;
				o[3] = seen ? e : 0;
				o[4] = 1.5e-3*m.pp*(m.psi_m + (m.ld - m.lq)*id)*iq;
				o[5] = 1e-3*turbine_torque(f, w/m.pp);
				o[6] = hypot(id, iq);
				o[7] = id;
				o[8] = iq;
				o[9] = d.obsv.idq.x;
				o[10] = d.obsv.idq.y;
				o[11] = psm_abs(d.u1);
				o[12] = d.state;
				o[13] = d.w_ref*d.base.n;
				o[14] = udc;
				o[15] = d.obsv.psi;
				o[16] = d.u_lim;
				o[17] = d.torque_hat;
				o[18] = i[0];
				o[19] = remainder(theta, 2*M_PI);
				o[20] = d.i_ref.x;
				o[21] = d.obsv.omega_hat*d.base.n;
				if (d.state == PSM_CLOSED && d.t > 0.1)
					e_peak = fmax(e_peak, fabs(e));
			}
		}
		trgo_old = trgo;

		for (k = 0, q = 0; k < 3; k++) {
			const double x = fmin(fmax(duty[k], b->m_low), b->m_up);
			const int upper = on && y <= x - b->dead*b->f, lower = on && y >= x + b->dead*b->f;
			leg_v[k] = leg(b, upper, lower, i[k], udc, &q);
			us += leg_v[k]/3;
			i_dc += q ? i[k] : 0;
		}
		for (k = 0; k < 3; k++)				/* the timer takes them one step after the TRGO */
			duty[k] = loaded[k];
		on = on_loaded;

		ua = leg_v[0] - us;
		ub = (leg_v[1] - leg_v[2])/sqrt(3.0);
		ud = ua*c + ub*s;
		uq = -ua*s + ub*c;
		te = 1.5*m.pp*(m.psi_m + (m.ld - m.lq)*id)*iq;
		did = (ud - m.rs*id + w*m.lq*iq)/m.ld;
		diq = (uq - m.rs*iq - w*(m.ld*id + m.psi_m))/m.lq;
		{									/* second step of the midpoint rule; the voltage turns backwards in this frame */
			const double x = id + h/2*did, z = iq + h/2*diq, a = w*h/2;
			did = (ud + a*uq - m.rs*x + w*m.lq*z)/m.ld;
			diq = (uq - a*ud - m.rs*z - w*(m.ld*x + m.psi_m))/m.lq;
		}
		id += h*did;
		iq += h*diq;
		theta += h*w;
		w += h*m.pp/f->j*(te - turbine_torque(f, w/m.pp));

		{									/* source, inductance, capacitor */
			const int on_line = !(t >= v->dip_from && t < v->dip_to);
			il += h/v->l*((on_line ? v->u : 0) - v->r*il - v->vf - udc);
			if (!(v->back && on_line) && il < 0)
				il = 0;
			udc += h/v->c*(il - i_dc);
		}
		if (!isfinite(id) || !isfinite(w))
			return -1000;
		if (d.fault)
			break;
	}
	info[0] = i_peak;
	info[1] = u_min;
	info[2] = u_max;
	info[3] = e_peak;
	info[4] = d.par.psi_m;
	info[5] = changes;
	info[90] = d.par.rs;
	info[91] = d.listen.omega;
	info[92] = d.listen.quality;
	info[93] = d.w_seen;
	info[94] = d.psi_seen;
	info[95] = d.tries;
	info[96] = theta;
	info[97] = calls;
	return d.fault ? -d.fault : row;
}
