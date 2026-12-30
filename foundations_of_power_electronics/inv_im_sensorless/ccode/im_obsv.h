/*
 * SPDX-License-Identifier: MIT
 * Rotor flux and speed of an induction motor with bemf_obsv of the library, unchanged.
 * Theory: note im_sensorless_fan of the repository repositories-documentation, section 6.
 */
#ifndef _IM_OBSV_
#define _IM_OBSV_

#include <bemf_obsv.h>
#include <im_motor.h>
#include <im_vec.h>

typedef struct im_obsv_s {
	BEMF_OBSV	obsv;		/* observer of the library: ls_norm = lsigma, psi_m_norm written at every step */
	IM_PAR		par;
	float		omega_lim;	/* limit of the estimated speed [pu] */
	float		psi_i;		/* amplitude of the rotor flux from the current model [pu] */
	float		slip;		/* slip, filtered like the speed [pu] */
	/* outputs, at the sample of the currents */
	float		theta;		/* angle of the rotor flux [rad] */
	IM_VEC		idq;		/* current along the flux and current that gives torque [pu] */
	float		psi;		/* amplitude of the rotor flux [pu] */
	float		omega_s;	/* speed of the flux [pu] */
	float		omega_r;	/* electrical speed of the rotor [pu] */
} im_obsv_t;
#define IM_OBSV im_obsv_t

/* gains: g of the flux [pu], omega_n [rad/s] and damping of the PLL, f_speed [Hz] of the speed */
void im_obsv_init(IM_OBSV *o, const IM_PAR *p, float ts, float omega_b, float g, float omega_n, float damping, float f_speed,
		float omega_lim);
/* parameters of the motor; can be called while the observer runs */
void im_obsv_par(IM_OBSV *o, const IM_PAR *p);
/* before every start: rotor flux psi at the sample of the current i, speed of the flux omega [pu] */
void im_obsv_start(IM_OBSV *o, IM_VEC psi, IM_VEC i, float omega);
/* every ts; u: voltage applied up to the sample of the current i [pu] */
void im_obsv_process(IM_OBSV *o, IM_VEC u, IM_VEC i);

#endif
