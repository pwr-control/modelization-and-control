/*
 * SPDX-License-Identifier: MIT
 * Speed of the rotor from a constant current, before the start.
 *
 * With a constant current vector I in the stator the rotor flux of a motor without flux grows and turns with the rotor:
 *     d(psi)/dt = rr*I - (alpha - j*omega)*psi       ->       induced voltage  e = d(psi)/dt = rr*I*exp(-(alpha - j*omega)*t)
 * The voltage that the current regulator needs is rs*I + e: a constant plus a vector that turns with the speed of the rotor
 * and decays with its time constant. The regulator is the sensor: no parameter of the motor enters in the speed, and the
 * errors of rs and of the dead time only move the constant part. A flux that is still in the rotor makes e larger.
 *
 * The mean voltage x of blocks of 2.5 ms follows  x(n+1) = z*x(n) + (1 - z)*c.  Least squares give z and c:
 *     speed = angle(z)/(time of a block),    c = rs*I + error of the inverter.
 */
#ifndef _IM_LISTEN_
#define _IM_LISTEN_

#include <im_vec.h>

#define IM_LISTEN_SKIP			0.015f		/* [s] until the current is constant */
#define IM_LISTEN_BLOCK			0.0025f		/* [s] speeds up to 200 Hz are seen without ambiguity */
#define IM_LISTEN_BLOCKS		120			/* 0.3 s */
#define IM_LISTEN_FAST			40			/* 0.1 s are enough for a rotor that turns fast */
#define IM_LISTEN_FAST_OMEGA	0.3f		/* [pu] */
#define IM_LISTEN_FAST_QUALITY	0.9f

typedef struct im_listen_s {
	float		omega_b;	/* [rad/s] */
	int			n_skip;		/* samples */
	int			n_block;	/* samples */
	/* sums */
	int			n;
	int			blocks;
	IM_VEC		acc;
	IM_VEC		old;
	IM_VEC		ref;		/* first block: subtracted from the others, for the precision of the sums */
	IM_VEC		sx, sy, syx;
	float		sxx, syy;
	/* results */
	float		omega;		/* electrical speed of the rotor [pu] */
	float		quality;	/* 1: the voltage is a clean spiral, 0: only noise */
	IM_VEC		steady;		/* constant part of the voltage [pu] */
	IM_VEC		induced;	/* turning part at the last sample [pu] */
} im_listen_t;
#define IM_LISTEN_T im_listen_t

void im_listen_init(IM_LISTEN_T *l, float ts, float omega_b);
void im_listen_start(IM_LISTEN_T *l);
/* every ts, from the first sample with the constant current on; u: voltage applied up to this sample. 1: finished */
int im_listen_process(IM_LISTEN_T *l, IM_VEC u);

#endif
