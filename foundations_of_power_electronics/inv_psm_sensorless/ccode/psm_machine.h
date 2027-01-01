/*
 * SPDX-License-Identifier: MIT
 * The machine as the control sees it: the data of the designer, the base values, the parameters in per unit.
 */
#ifndef _PSM_MACHINE_
#define _PSM_MACHINE_

/* one three-phase system of the machine, with the inductor or the cable between inverter and machine */
typedef struct psm_data_s {
	float	pole_pairs;
	float	n_nom;				/* rated speed [r/min] */
	float	i_nom;				/* rated current, rms [A] */
	float	rs;					/* [ohm] */
	float	ld;					/* [H] */
	float	lq;					/* [H] */
	float	psi_m;				/* flux of the magnets, peak of a phase [Vs] */
} psm_data_t;
#define PSM_DATA psm_data_t

/* base values, the same as in inv_psm: 1 pu of voltage is the back-EMF at the rated speed, peak of a phase */
typedef struct psm_base_s {
	float	u;					/* [V] */
	float	i;					/* [A] */
	float	omega;				/* electrical [rad/s] */
	float	n;					/* [r/min] */
	float	torque;				/* [Nm] */
	float	power;				/* [W] */
} psm_base_t;
#define PSM_BASE psm_base_t

typedef struct psm_par_s {
	float	rs;					/* with the resistance of the semiconductors */
	float	ld;
	float	lq;
	float	psi_m;				/* 1 with the magnets of the data; measured if the rotor already turns at the start */
} psm_par_t;
#define PSM_PAR psm_par_t

/* 0: the data make sense; otherwise the number of the first value that does not */
int psm_data_check(const PSM_DATA *m);
void psm_base_init(PSM_BASE *b, const PSM_DATA *m);
void psm_par_init(PSM_PAR *p, const PSM_BASE *b, const PSM_DATA *m);
/* current along d that gives the torque with the smallest total current, for the current iq */
float psm_mtpa(const PSM_PAR *p, float iq);

#endif
