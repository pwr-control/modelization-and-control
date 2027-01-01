/*
 * SPDX-License-Identifier: MIT
 * Angle of the magnets at standstill and at low speed, from the saliency of the machine: see the note psm_nonlinear_observer.
 *
 * A voltage u*cos(a*n) is added along the estimated magnets, a = 2*pi/N. If the estimate is wrong by delta, the current of this
 * frequency has a part across them:
 *     i_q = k/2*sin(2*delta)*sin(a*(n - 1.5)),   k = u*h/(2*sin(a/2))*(1/ld - 1/lq)
 * (h: step in per unit; the voltage of the sample n acts from n + 1 to n + 2). Its product with the sine, averaged over a period,
 * gives delta: north and south of the magnets look the same. The average of the current over a period is the current without the
 * injection, for the regulators.
 */
#ifndef _PSM_INJECT_
#define _PSM_INJECT_

#include <psm_machine.h>
#include <psm_vec.h>

#define PSM_INJECT_N			16		/* samples in a period: 500 Hz with ts = 125 us */
#define PSM_INJECT_FADE			0.02f	/* [s] to switch the injection on and off */
#define PSM_INJECT_LIMIT		0.5f	/* [rad] largest value of delta */

typedef struct psm_inject_s {
	float		u;			/* amplitude of the voltage [pu] */
	float		k;			/* [pu] */
	float		fade;		/* change of the level in a sample */
	float		level;		/* 0: off, 1: on */
	int			n;
	PSM_VEC		i[PSM_INJECT_N];
	float		e[PSM_INJECT_N];
	/* outputs */
	PSM_VEC		mean;		/* current without the injection */
	float		delta;		/* error of the estimated angle [rad] */
} psm_inject_t;
#define PSM_INJECT_T psm_inject_t

void psm_inject_init(PSM_INJECT_T *x, const PSM_PAR *p, float u, float ts, float omega_b);
/* before every start: current in the estimated frame */
void psm_inject_start(PSM_INJECT_T *x, PSM_VEC idq);
/* the estimated frame is turned by 180 degrees */
void psm_inject_turn(PSM_INJECT_T *x);
/* every ts; idq: current at this sample in the estimated frame; on: whether the injection is wanted. Returns the voltage to add along d */
float psm_inject_process(PSM_INJECT_T *x, PSM_VEC idq, int on);

#endif
