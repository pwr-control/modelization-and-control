/*
 * SPDX-License-Identifier: MIT
 * Adaptive observer of a permanent magnet synchronous machine: currents, flux of the stator, speed, angle of the magnets.
 * Theory and tuning: note psm_nonlinear_observer of the repository repositories-documentation; equations of G. Cignali, doctoral
 * thesis, Bologna 2013, eq. (2.40), with Ld along d and Lq along q, so that one function serves machines with any saliency.
 *
 * In per unit, in the frame of the estimated magnets, which turns at w0; e = i - i_hat, j the rotation by 90 degrees:
 *     f = psi_hat - lq*i                                       active flux, psi_m + (ld - lq)*i_d along the magnets
 *     eps = w_hat*f + chi                                      back-EMF, divided by j
 *     xi = -k_psi*(psi_hat - (psi_m + ld*i_d + j*lq*i_q))
 *     d(psi_hat)/dt = -rs*i - j*w0*psi_hat + u + xi
 *     d(chi)/dt     = -j*w0*chi + j*ki*e - m*w_hat*xi          m = 1 at low speed, 0 from 0.4 pu on
 *     ldq*d(i_hat)/dt = -rs*i_hat - j*(w_hat*psi_hat + chi) + (w0 - w_hat)*(ld*i_q - j*lq*i_d) + u + kp*e
 *     d(w_hat)/dt   = g*[(psi_hat - ld*i).q*e.d - (psi_hat - lq*i).d*e.q]
 * The angle of eps is the error of the frame: a PI regulator brings it to zero,
 *     w0 = w_hat + k*angle + x0,   d(x0)/dt = k_i*angle
 * During the start another measure of the error takes its place, with the weight 1 - c: the imposed current, or the injection.
 */
#ifndef _PSM_OBSV_
#define _PSM_OBSV_

#include <psm_machine.h>
#include <psm_vec.h>

typedef struct psm_gains_s {
	float	kp;			/* current [pu] */
	float	ki;			/* auxiliary variable chi [pu] */
	float	g;			/* speed [pu] */
	float	k_psi;		/* flux [pu] */
	float	ka, kai;	/* frame on the back-EMF [1/s], [1/s^2] */
	float	kas, kais;	/* frame on the error given by the start [1/s], [1/s^2] */
} psm_gains_t;
#define PSM_GAINS psm_gains_t

typedef struct psm_obsv_s {
	PSM_PAR		par;
	PSM_GAINS	gain;
	float		ts;
	float		omega_b;
	float		h;			/* step: ts*omega_b */
	/* states, at the next sample */
	float		theta_0;	/* frame [rad] */
	float		omega_hat;	/* [pu] */
	PSM_VEC		i_hat;
	PSM_VEC		psi_hat;
	PSM_VEC		chi;
	float		x0;			/* [rad/s] */
	/* outputs, at this sample */
	float		theta;		/* angle of the magnets [rad] */
	float		omega_0;	/* speed of the frame [pu] */
	float		omega;		/* speed of the rotor [pu] */
	PSM_VEC		idq;		/* current in the frame of the magnets */
	float		delta;		/* angle of the back-EMF in the frame [rad]: 0 when the observer has converged */
	float		psi;		/* amplitude of the back-EMF over the speed: psi_m + (ld - lq)*i_d */
} psm_obsv_t;
#define PSM_OBSV psm_obsv_t

/* gains from the bandwidths [rad/s] of current, auxiliary variable and speed, and from the natural frequencies [rad/s] of the two
 * alignment loops, with damping 1 */
void psm_gains_init(PSM_GAINS *g, const PSM_PAR *p, float omega_b, float w_i, float w_chi, float w_gamma, float k_psi, float w_a, float w_as);
void psm_obsv_init(PSM_OBSV *o, float ts, float omega_b);
/* before every start: angle of the magnets, speed and current (frame of the stator) at this sample */
void psm_obsv_start(PSM_OBSV *o, const PSM_PAR *p, const PSM_GAINS *g, float theta, float omega, PSM_VEC i);
/* every ts; i: current at this sample, u: voltage applied from this sample to the next one, both in the frame of the stator;
 * ds: error of the frame given by the start [rad]; c: weight of the back-EMF, 1 when the start is over */
void psm_obsv_process(PSM_OBSV *o, PSM_VEC i, PSM_VEC u, float ds, float c);

#endif
