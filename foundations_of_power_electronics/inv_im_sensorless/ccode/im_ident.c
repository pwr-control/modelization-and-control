/*
 * SPDX-License-Identifier: MIT
 * Parameters of the motor, measured with the rotor at rest: see im_ident.h.
 */
#include <im_ident.h>

#define BLOCK					80			/* samples added before they go in a long sum, for the precision of the floats */
#define MOVED					0.004f		/* [pu] induced voltage across the axis: the rotor turns */

static void next_phase(IM_IDENT_T *o, int phase)
{
	int j;

	o->phase = phase;
	o->n = 0;
	o->k = 0;
	o->u_k = o->i_k = o->across_k = 0.0f;
	o->u_int = o->i_int = 0.0f;
	for (j = 0; j < 3; j++) {
		o->u_seg[j] = o->i_seg[j] = 0.0f;
		o->n_seg[j] = 0;
	}
	o->angle = 0.0f;
	o->zu = o->zi = im_vec(0.0f, 0.0f);
}

void im_ident_init(IM_IDENT_T *o, float ts, float omega_b, float scale)
{
	o->ts = ts;
	o->omega_b = omega_b;
	o->scale = scale;
	o->across = 0.0f;
	o->u_a = o->i_a = o->flux_a = o->u_b = o->i_b = o->flux_b = 0.0f;
	o->z_slow = o->z_fast = im_vec(0.0f, 0.0f);
	o->psi_a = o->psi_b = 0.0f;
	next_phase(o, IM_IDENT_HOLD);
}

/* Constant current: integrals over the phase, means of the last three sixths of it. 1: the phase is over; u, i: values to
 * which voltage and current tend, flux: change of the flux of the stator in the phase [pu] */
static int constant_current(IM_IDENT_T *o, float u, float i, float across, float *u_end, float *i_end, float *flux)
{
	const int n_end = (int)(IM_IDENT_T_HOLD/o->ts + 0.5f);
	int sixth, j;
	float u_seg[3], d1, d2, r;

	o->u_k += u;
	o->i_k += i;
	o->across_k += across;
	if (++o->k < BLOCK)
		return 0;
	sixth = 6*o->n/n_end;
	if (sixth >= 3) {
		j = sixth > 5 ? 2 : sixth - 3;
		o->u_seg[j] += o->u_k;
		o->i_seg[j] += o->i_k;
		o->n_seg[j] += BLOCK;
		o->across = fmaxf(o->across, fabsf(o->across_k)*(1.0f/BLOCK));
	}
	o->u_int += o->u_k*o->ts;
	o->i_int += o->i_k*o->ts;
	o->k = 0;
	o->u_k = o->i_k = o->across_k = 0.0f;
	if (o->n < n_end)
		return 0;

	/* the means approach the end like r^n: the value to which they tend */
	for (j = 0; j < 3; j++)
		u_seg[j] = o->u_seg[j]/(float)o->n_seg[j];
	d1 = u_seg[1] - u_seg[0];
	d2 = u_seg[2] - u_seg[1];
	r = fabsf(d1) > 1.0e-7f ? im_limit(d2/d1, 0.0f, 0.8f) : 0.0f;
	*u_end = u_seg[2] + d2*r/(1.0f - r);
	*i_end = o->i_seg[2]/(float)o->n_seg[2];
	*flux = o->omega_b*(o->u_int - *u_end*o->i_int/ *i_end);
	return 1;
}

/* Small alternating current on the constant one: impedance over n_mean periods, after n_wait periods. 1: the phase is over */
static int impedance(IM_IDENT_T *o, float u, float i, float f, int n_wait, int n_mean, IM_VEC *z)
{
	const float step = IM_2PI*f*o->ts;
	const int n_period = (int)(1.0f/(f*o->ts) + 0.5f);
	const IM_VEC turn = im_unit(-o->angle);

	if (o->n > n_wait*n_period) {
		o->zu = im_add(o->zu, im_scale(turn, u));
		o->zi = im_add(o->zi, im_scale(turn, i));
	}
	o->angle = im_wrap(o->angle + step);
	if (o->n < (n_wait + n_mean)*n_period)
		return 0;
	/* u is the mean between two samples of i: half a sample late */
	*z = im_mul(im_div(o->zu, o->zi), im_unit(0.5f*step));
	return 1;
}

float im_ident_process(IM_IDENT_T *o, IM_VEC u, IM_VEC i)
{
	float u_end, i_end, flux;

	o->n++;
	switch (o->phase) {
	case IM_IDENT_HOLD:
		if (constant_current(o, u.x, i.x, u.y, &u_end, &i_end, &flux))
			next_phase(o, o->across > MOVED ? IM_IDENT_MOVED : IM_IDENT_REVERSE);
		break;
	case IM_IDENT_REVERSE:
		if (constant_current(o, u.x, i.x, u.y, &u_end, &i_end, &flux)) {
			o->u_a = -u_end;
			o->i_a = -i_end;
			o->flux_a = -0.5f*flux;
			next_phase(o, IM_IDENT_SLOW);
		}
		break;
	case IM_IDENT_SLOW:
		if (impedance(o, u.x, i.x, IM_IDENT_F_SLOW, 1, 4, &o->z_slow))
			next_phase(o, IM_IDENT_FAST);
		break;
	case IM_IDENT_FAST:
		if (impedance(o, u.x, i.x, IM_IDENT_F_FAST, 3, 6, &o->z_fast))
			next_phase(o, IM_IDENT_LARGE);
		break;
	case IM_IDENT_LARGE:
		if (constant_current(o, u.x, i.x, u.y, &u_end, &i_end, &flux)) {
			o->u_b = -u_end;
			o->i_b = -i_end;
			o->flux_b = -flux;
			next_phase(o, o->across > MOVED ? IM_IDENT_MOVED : IM_IDENT_DONE);
		}
		break;
	default:
		break;
	}

	switch (o->phase) {
	case IM_IDENT_HOLD:
		return o->scale*IM_IDENT_I_A;
	case IM_IDENT_REVERSE:
		return -o->scale*IM_IDENT_I_A;
	case IM_IDENT_SLOW:
	case IM_IDENT_FAST:
		return o->scale*(IM_IDENT_I_AC*sinf(o->angle) - IM_IDENT_I_A);
	case IM_IDENT_LARGE:
		return -o->scale*IM_IDENT_I_B;
	default:
		return 0.0f;
	}
}

/* Lm/Lr from the magnetizing inductance Lm^2/Lr of the inverse-gamma circuit and from the leakage of the rotor */
static float coupling(float lm, float leak)
{
	const float l = 0.5f*(lm + sqrtf(lm*lm + 4.0f*lm*leak));

	return l/(l + leak);
}

void im_ident_result(IM_IDENT_T *o, IM_PAR *p, float psi_ref)
{
	const float w1 = IM_2PI*IM_IDENT_F_SLOW/o->omega_b;
	const float w2 = IM_2PI*IM_IDENT_F_FAST/o->omega_b;
	const float rs = (o->u_b - o->u_a)/(o->i_b - o->i_a);
	float rr = o->z_slow.x - rs;
	float lsigma = o->z_fast.y/w2;
	float ld = 0.5f*o->flux_a/o->i_a;			/* magnetizing inductance for the small alternating current */
	float x, q, i_ref, leak, k_small, k_large;
	int k;

	/* z = rs + j*w*lsigma + j*w*ld*rr/(rr + j*w*ld): three values unknown, four equations; rs is known better from the
	 * constant currents, so its equation is left out */
	for (k = 0; k < 8; k++) {
		x = w1*ld/fmaxf(rr, 0.001f);
		rr = (o->z_slow.x - rs)*(1.0f + 1.0f/(x*x));
		q = w2*ld/fmaxf(rr, 0.001f);
		lsigma = (o->z_fast.y - rr*q/(1.0f + q*q))/w2;
		q = im_limit((o->z_slow.y - w1*lsigma)/fmaxf(rr, 0.001f), 0.03f, 0.45f);		/* x/(1 + x^2) */
		ld = 0.5f*(1.0f + sqrtf(1.0f - 4.0f*q*q))/q*rr/w1;
	}
	/* the small current sees less magnetizing inductance than the large one, because the iron is saturated by the constant
	 * current: with half of the leakage in the rotor the values are brought to the circuit of the large current */
	leak = 0.5f*lsigma;
	k_small = coupling(ld, leak);
	k_large = coupling(fmaxf(o->flux_a/o->i_a - lsigma, 0.5f), leak);
	rr *= k_large*k_large/(k_small*k_small);
	lsigma += leak*(k_large - k_small);

	o->psi_a = o->flux_a - lsigma*o->i_a;
	o->psi_b = o->psi_a + o->flux_b - lsigma*(o->i_b - o->i_a);
	if (psi_ref <= o->psi_a || o->psi_b <= o->psi_a + 0.02f)
		i_ref = psi_ref*o->i_a/fmaxf(o->psi_a, 0.05f);
	else
		i_ref = o->i_a + (psi_ref - o->psi_a)*(o->i_b - o->i_a)/(o->psi_b - o->psi_a);
	i_ref = im_limit(i_ref, 0.05f, 0.95f*o->i_b);

	p->rs = rs;
	p->rr = rr;
	p->lsigma = lsigma;
	p->lm = psi_ref/i_ref;
	p->psi_k = psi_ref;
	p->lsat = im_limit((o->psi_b - psi_ref)/(o->i_b - i_ref), 0.05f, p->lm);		/* through the second point */
	/* current I in the phase u and -I/2 in the others: the three errors add up to 4/3 of one */
	p->u_err += 0.75f*(o->u_a - rs*o->i_a);
	o->par = *p;
}
