/*
 * SPDX-License-Identifier: MIT
 * Motor, fan and average inverter around the C code of the control, for check_drive.py. One call is one run.
 *
 * Machine in SI units, space vectors of peak phase values in the frame of the stator: leakage of the stator, magnetizing
 * inductance that saturates, two cages in the rotor (the deep bars of a real motor: the resistance grows with the frequency).
 * Fan: laws of the block `propeller` of the library. Inverter: mean voltage of a sampling period, with the error of the dead
 * time and of the semiconductors. The control works in single precision, everything else in double precision.
 */
#include <complex.h>
#include <math.h>
#include <stdlib.h>

#include <im_drive.h>

typedef double complex cplx;

typedef struct {
	double rs, lls, r1, l1, r2, l2;		/* ohm, H: stator, cage 1, cage 2 */
	double lm, ksat, nsat, psi0;		/* H at the flux psi0 [Vs] of the air gap; share ksat of the current by saturation */
	double pp;
	double wire_a, wire_b, wire_c;		/* ohm in series with each phase: 0, or 100 for a wire that is not connected */
} motor_t;

typedef struct {
	double j, t_nom, w_nom, t_brk, t_c, w_brk, t_wind;		/* kg m2 with the motor, Nm, rad/s */
} load_t;

typedef struct {
	double udc, ripple;					/* V, share */
	double u_err, i_zero, r_on;			/* true error of a phase [V], [A], [ohm] */
	double noise, off_a, off_b, gain_a, lsb;			/* sensors [A] */
	double dip_from, dip_to, dip_udc;	/* s, s, V */
} supply_t;

typedef struct {
	double w0;							/* electrical speed at the start [rad/s] */
	double psi0;						/* rotor flux at the start [Vs] */
	double t_end, n_ref, t_ref2, n_ref2;
	double t_off, t_on;					/* the command of the start is missing between the two times [s] */
	double t_warm, warm;				/* the motor has become warm at t_warm [s]: resistances multiplied by warm */
	int identify, sub, seed, n_out;
	int use_par;						/* 1: par is given to the control */
} run_t;

#define COLS 21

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

/* air gap flux: s = k0*psi_m + i_m(psi_m) along s */
static cplx air_gap(const motor_t *m, cplx s, double k0, double *guess)
{
	const double a = cabs(s);
	double x = *guess;
	int k;

	for (k = 0; k < 20; k++) {
		const double q = pow(fabs(x)/m->psi0, m->nsat);
		const double f = x*(k0 + ((1 - m->ksat) + m->ksat*q)/m->lm) - a;
		const double df = k0 + ((1 - m->ksat) + m->ksat*(m->nsat + 1)*q)/m->lm;
		const double dx = f/df;
		x -= dx;
		if (fabs(dx) < 1e-12)
			break;
	}
	*guess = x;
	return a > 1e-12 ? x*s/a : 0;
}

typedef struct {
	cplx ps, p1, p2;					/* fluxes of the stator and of the two cages */
	double w;							/* electrical speed */
	double guess;
} state_t;

static double fan_torque(const load_t *f, double w)
{
	const double x = w/(sqrt(2.0)*f->w_brk);
	return f->t_nom*(w/f->w_nom)*fabs(w/f->w_nom) - f->t_wind
		+ sqrt(2*exp(1.0))*(f->t_brk - f->t_c)*exp(-x*x)*x + f->t_c*tanh(w/(f->w_brk/10));
}

/* voltage lost between the inverter and the motor: square waves of the transistors, wires */
static cplx lost(const motor_t *m, cplx i, double v, double zero)
{
	const double ia = creal(i), ib = -0.5*creal(i) + 0.5*sqrt(3.0)*cimag(i), ic = -ia - ib;
	const double a = v*fmin(fmax(ia/zero, -1), 1) + m->wire_a*ia;
	const double b = v*fmin(fmax(ib/zero, -1), 1) + m->wire_b*ib;
	const double c = v*fmin(fmax(ic/zero, -1), 1) + m->wire_c*ic;
	return (2*a - b - c)/3 + I*(b - c)/sqrt(3.0);
}

static void currents(const motor_t *m, state_t *x, int on, cplx *is, cplx *i1, cplx *i2)
{
	const double k0 = (on ? 1/m->lls : 0) + 1/m->l1 + 1/m->l2;
	const cplx pm = air_gap(m, (on ? x->ps/m->lls : 0) + x->p1/m->l1 + x->p2/m->l2, k0, &x->guess);
	*is = on ? (x->ps - pm)/m->lls : 0;
	*i1 = (x->p1 - pm)/m->l1;
	*i2 = (x->p2 - pm)/m->l2;
	if (!on)
		x->ps = pm;
}

static state_t deriv(const motor_t *m, const load_t *f, const supply_t *v, state_t *x, cplx u, int on)
{
	state_t d;
	cplx is, i1, i2;

	currents(m, x, on, &is, &i1, &i2);
	d.ps = on ? u - lost(m, is, v->u_err, v->i_zero) - (m->rs + v->r_on)*is : 0;
	d.p1 = -m->r1*i1 + I*x->w*x->p1;
	d.p2 = -m->r2*i2 + I*x->w*x->p2;
	d.w = m->pp/f->j*(1.5*m->pp*cimag(conj(x->ps)*is) - fan_torque(f, x->w/m->pp));
	d.guess = 0;
	return d;
}

static state_t add(const state_t *x, const state_t *d, double h)
{
	state_t y = *x;
	y.ps += h*d->ps;
	y.p1 += h*d->p1;
	y.p2 += h*d->p2;
	y.w += h*d->w;
	return y;
}

/* out: rows of COLS values every n_out samples; par: the values of IM_PAR, given to the control with use_par, always
 * overwritten with those at the end. Returns the number of rows, negative after a fault */
int simulate(const motor_t *cold, const load_t *f, const supply_t *v, const double *plate, const double *inv, const run_t *r,
		double *par, int n_rows, double *out, double *info)
{
	static _Thread_local IM_DRIVE d;
	motor_t motor = *cold;
	const motor_t *m = &motor;
	const IM_NAMEPLATE np = {(float)plate[0], (float)plate[1], (float)plate[2], (float)plate[3], (float)plate[4], (float)plate[5]};
	const IM_INVERTER iv = {(float)inv[0], (float)inv[1], (float)inv[2], (float)inv[3], (float)inv[4], (float)inv[5], (float)inv[6]};
	const double ts = inv[0], h = ts/r->sub;
	const double lr = m->lm + 1/(1/m->l1 + 1/m->l2);
	const long n = lround(r->t_end/ts);
	IM_DRIVE_INPUT in;
	state_t x = {r->psi0, r->psi0, r->psi0, r->w0, r->psi0};
	double du = 0, dv = 0, dw = 0, i_peak = 0;
	unsigned seed = (unsigned)r->seed*7919u + 1u;
	int on = 0, row = 0, state = -1, changes = 0, ident_done = 0;
	long k;

	im_drive_init(&d, &np, &iv, NULL);
	if (r->use_par) {
		const IM_PAR p = {(float)par[0], (float)par[1], (float)par[2], (float)par[3], (float)par[4], (float)par[5], (float)par[6]};
		im_drive_set_par(&d, &p);
	}
	for (k = 0; k < n; k++) {
		const double t = k*ts;
		const double dip = t >= v->dip_from && t < v->dip_to;
		const double udc = dip ? v->dip_udc : v->udc*(1 + v->ripple*cos(2*M_PI*300*t));
		cplx is, i1, i2, u, e;
		double ia, ib;
		int s;

		if (t >= r->t_warm) {
			motor.rs = cold->rs*r->warm;
			motor.r1 = cold->r1*r->warm;
			motor.r2 = cold->r2*r->warm;
		}
		currents(m, &x, on, &is, &i1, &i2);
		ia = creal(is);
		ib = -0.5*creal(is) + 0.5*sqrt(3.0)*cimag(is);
		i_peak = fmax(i_peak, cabs(is));
		in.i_u = (float)(v->lsb*rint((ia*v->gain_a + v->off_a + v->noise*gauss(&seed))/v->lsb));
		in.i_v = (float)(v->lsb*rint((ib + v->off_b + v->noise*gauss(&seed))/v->lsb));
		in.i_w = -in.i_u - in.i_v;
		in.u_dc = (float)udc;
		in.n_ref = (float)(t < r->t_ref2 ? r->n_ref : r->n_ref2);
		in.run = !(t >= r->t_off && t < r->t_on);
		in.identify = (unsigned char)r->identify;
		im_drive_process(&d, &in);
		if (d.state != state && changes < 40) {
			info[3 + 2*changes] = t;
			info[4 + 2*changes++] = d.state;
			state = d.state;
		}
		if (d.identified == 1 && !ident_done && !r->use_par)
			ident_done = 1;

		if (k % r->n_out == 0 && row < n_rows) {
			const cplx pr = (x.p1/m->l1 + x.p2/m->l2)/(1/m->l1 + 1/m->l2)*(m->lm/lr);
			double *o = out + COLS*row++;
			o[0] = t;
			o[1] = x.w/m->pp*30/M_PI;
			o[2] = d.n_hat;
			o[3] = cabs(pr)*d.base.omega/d.base.u;
			o[4] = d.state >= IM_FLUX && d.state <= IM_CLOSED ? d.obsv.psi : 0;
			e = cexp(I*d.obsv.theta)*conj(pr);
			o[5] = cabs(pr) > 1e-4 && o[4] > 0 ? carg(e)*180/M_PI : 0;
			o[6] = 1.5*m->pp*cimag(conj(x.ps)*is);
			o[7] = fan_torque(f, x.w/m->pp);
			o[8] = cabs(is);
			o[9] = d.obsv.idq.x;
			o[10] = d.obsv.idq.y;
			o[11] = im_abs(d.u1);
			o[12] = d.state;
			o[13] = d.w_ref*d.base.n;
			o[14] = udc;
			o[15] = ia;
			o[16] = d.u2.x;
			o[17] = d.u2.y;
			o[18] = d.i.x;
			o[19] = d.i.y;
			o[20] = carg(pr);
		}

		/* the machine up to the next sample, with the duty cycles of the last call but one */
		u = 2.0/3*((du - 0.5) + (dv - 0.5)*cexp(I*2*M_PI/3) + (dw - 0.5)*cexp(-I*2*M_PI/3))*udc;
		for (s = 0; s < r->sub; s++) {
			state_t a, b, c, g, y;
			a = deriv(m, f, v, &x, u, on);
			y = add(&x, &a, h/2);
			b = deriv(m, f, v, &y, u, on);
			y = add(&x, &b, h/2);
			c = deriv(m, f, v, &y, u, on);
			y = add(&x, &c, h);
			g = deriv(m, f, v, &y, u, on);
			x.ps += h/6*(a.ps + 2*b.ps + 2*c.ps + g.ps);
			x.p1 += h/6*(a.p1 + 2*b.p1 + 2*c.p1 + g.p1);
			x.p2 += h/6*(a.p2 + 2*b.p2 + 2*c.p2 + g.p2);
			x.w += h/6*(a.w + 2*b.w + 2*c.w + g.w);
			if (!on)
				currents(m, &x, 0, &is, &i1, &i2);
		}
		on = d.pwm_on;
		du = d.duty[0];
		dv = d.duty[1];
		dw = d.duty[2];
		if (!isfinite(creal(x.ps)) || !isfinite(x.w))
			return -1000;
		if (d.fault)
			break;
	}
	par[0] = d.par.rs;
	par[1] = d.par.lsigma;
	par[2] = d.par.rr;
	par[3] = d.par.lm;
	par[4] = d.par.lsat;
	par[5] = d.par.psi_k;
	par[6] = d.par.u_err;
	info[0] = d.identified;
	info[1] = i_peak;
	info[2] = changes;
	info[84] = d.listen.omega;
	info[85] = d.listen.quality;
	info[86] = d.listen.steady.x;
	info[87] = d.w_seen;
	info[88] = d.leakage;
	return d.fault ? -d.fault : row;
}
