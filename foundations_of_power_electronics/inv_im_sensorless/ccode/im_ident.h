/*
 * SPDX-License-Identifier: MIT
 * Parameters of the motor, measured with the rotor at rest. The current stays on the axis of the phase u, so there is no
 * torque; the inverter is the only instrument.
 *
 *   phase      current                         gives
 *   HOLD       +i_a                            magnetizes; if the rotor turns the measurement is given up
 *   REVERSE    -i_a                            the integral of the voltage is twice the flux at i_a
 *   SLOW       -i_a + i_ac at 5 Hz             impedance: resistance of the rotor
 *   FAST       -i_a + i_ac at 15 Hz            impedance: leakage inductance
 *   LARGE      -i_b                            second point: resistance of the stator, voltage error of the inverter and the
 *                                              flux at i_b (saturation)
 *
 * About 11 s. The current never crosses zero while something is measured, apart from the reversal, so the error of the
 * dead time is a constant and does not enter in the resistances, in the leakage and in the flux.
 */
#ifndef _IM_IDENT_
#define _IM_IDENT_

#include <im_motor.h>
#include <im_vec.h>

#define IM_IDENT_I_A			0.45f		/* [pu] about the magnetizing current: 0.34 to 0.50 in the catalogues */
#define IM_IDENT_I_B			1.0f		/* [pu] */
#define IM_IDENT_I_AC			0.2f		/* [pu] */
#define IM_IDENT_T_HOLD			3.0f		/* [s] several time constants of the rotor (0.3 to 0.7 s) */
#define IM_IDENT_F_SLOW			5.0f		/* [Hz] low enough for the bars of the rotor to have no skin effect */
#define IM_IDENT_F_FAST			15.0f		/* [Hz] */

enum im_ident_phase_e {
	IM_IDENT_HOLD = 0,
	IM_IDENT_REVERSE = 1,
	IM_IDENT_SLOW = 2,
	IM_IDENT_FAST = 3,
	IM_IDENT_LARGE = 4,
	IM_IDENT_DONE = 5,
	IM_IDENT_MOVED = 6			/* the rotor turned: no result */
};

typedef struct im_ident_s {
	float		ts;
	float		omega_b;
	float		scale;			/* the levels of the current are multiplied by this, for a small inverter */
	int			phase;
	int			n;				/* samples in this phase */
	/* sums */
	int			k;
	float		u_k, i_k, across_k;
	float		u_int, i_int;	/* integrals over the phase [pu*s] */
	float		u_seg[3], i_seg[3];
	int			n_seg[3];
	float		angle;
	IM_VEC		zu, zi;
	float		across;			/* largest voltage across the axis of the current [pu] */
	/* measured in the phases */
	float		u_a, i_a, flux_a;
	float		u_b, i_b, flux_b;
	IM_VEC		z_slow, z_fast;
	/* result */
	IM_PAR		par;
	float		psi_a, psi_b;	/* points of the magnetizing curve, at i_a and i_b */
} im_ident_t;
#define IM_IDENT_T im_ident_t

void im_ident_init(IM_IDENT_T *o, float ts, float omega_b, float scale);
/* every ts; u: voltage applied up to the sample of the current i. Returns the reference of the current on the axis u */
float im_ident_process(IM_IDENT_T *o, IM_VEC u, IM_VEC i);
/* after IM_IDENT_DONE: parameters, with lm at the flux psi_ref; u_err of p: the compensation that was active */
void im_ident_result(IM_IDENT_T *o, IM_PAR *p, float psi_ref);

#endif
