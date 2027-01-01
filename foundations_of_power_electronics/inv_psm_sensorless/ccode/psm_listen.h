/*
 * SPDX-License-Identifier: MIT
 * Speed and angle of the rotor before the start, from the back-EMF.
 *
 * The regulators of the current keep it at zero; the voltage that they need is the back-EMF of the magnets, and
 *     e = u - rs*i - lq*di/dt = j*omega*psi*exp(j*theta)
 * turns with the rotor. The mean e of short blocks follows  x(n+1) = z*x(n) + (1 - z)*c ; least squares give z and the constant c,
 * the error of the inverter and of the sensors:
 *     speed = angle(z)/(time of a block),   flux of the magnets = (x - c)/(j*speed), amplitude and angle.
 * The same method as im_listen of inv_im_sensorless: there the vector decays, here it does not. Two turns of the rotor are enough; a
 * rotor that has not made them at the end is slow or still. When this is enough to know, a small back-EMF says it much earlier.
 */
#ifndef _PSM_LISTEN_
#define _PSM_LISTEN_

#include <psm_vec.h>

#define PSM_LISTEN_BLOCK		1.25f		/* [rad] turned in a block at the rated speed: 2.5 times that speed is seen without ambiguity */
#define PSM_LISTEN_BLOCKS		120			/* 24 periods of the rated frequency */
#define PSM_LISTEN_FAST			20			/* smallest number of blocks */
#define PSM_LISTEN_ANGLE		12.5f		/* [rad] two turns */
#define PSM_LISTEN_QUALITY		0.9f

typedef struct psm_listen_s {
	float		rs, lq;		/* [pu] */
	int			n_block;	/* samples */
	float		time;		/* of a block [pu]: angle at the rated speed */
	float		small;		/* back-EMF below which the speed does not matter [pu]: the result is then a rotor at rest */
	/* sums */
	int			n;
	int			blocks;
	PSM_VEC		acc;
	PSM_VEC		i_block;	/* current at the beginning of the block */
	PSM_VEC		old;
	PSM_VEC		ref;		/* first block: subtracted from the others, for the precision of the sums */
	PSM_VEC		sx, sy, syx;
	float		sxx, syy;
	/* results */
	float		omega;		/* electrical speed of the rotor [pu] */
	float		quality;	/* 1: the voltage is a clean circle, 0: only noise */
	PSM_VEC		flux;		/* flux of the magnets at the last sample [pu] */
} psm_listen_t;
#define PSM_LISTEN_T psm_listen_t

void psm_listen_init(PSM_LISTEN_T *l, float ts, float omega_b, float small);
/* i: current at the first sample */
void psm_listen_start(PSM_LISTEN_T *l, float rs, float lq, PSM_VEC i);
/* every ts; u: voltage applied up to this sample, i: current at this sample. 1: finished */
int psm_listen_process(PSM_LISTEN_T *l, PSM_VEC u, PSM_VEC i);

#endif
