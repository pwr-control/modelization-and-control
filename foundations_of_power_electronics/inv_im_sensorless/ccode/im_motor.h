/*
 * SPDX-License-Identifier: MIT
 * The motor as the control sees it: the nameplate, the base values and four parameters.
 */
#ifndef _IM_MOTOR_
#define _IM_MOTOR_

/* what is written on the motor, for the connection in use (star or delta) */
typedef struct im_nameplate_s {
	float	p_nom;				/* rated power at the shaft [W] */
	float	u_nom;				/* rated voltage, line to line [V] */
	float	i_nom;				/* rated current [A] */
	float	f_nom;				/* rated frequency [Hz] */
	float	n_nom;				/* rated speed [r/min] */
	float	cosphi;				/* power factor at the rated load */
} im_nameplate_t;
#define IM_NAMEPLATE im_nameplate_t

/* base values: 1 pu of voltage and current are the peak values of a phase at the rated point */
typedef struct im_base_s {
	float	u;					/* [V] */
	float	i;					/* [A] */
	float	omega;				/* electrical [rad/s] */
	float	n;					/* speed of the shaft at omega without slip [r/min] */
	float	torque;				/* [Nm] */
	float	pole_pairs;
	float	eta;				/* efficiency that follows from the nameplate */
	float	slip;				/* rated slip [pu] */
} im_base_t;
#define IM_BASE im_base_t

/* inverse-gamma circuit in per unit: all the leakage in the stator, rotor seen through the ratio Lm/Lr. The magnetizing
 * curve has two straight parts: psi = lm*i up to the flux psi_k, then lsat more for each further unit of current */
typedef struct im_par_s {
	float	rs;					/* resistance of the stator, with that of the semiconductors */
	float	lsigma;				/* leakage inductance */
	float	rr;					/* resistance of the rotor */
	float	lm;					/* magnetizing inductance up to the flux psi_k */
	float	lsat;				/* slope of the magnetizing curve above it */
	float	psi_k;
	float	u_err;				/* voltage lost in a phase of the inverter: dead time and semiconductors */
} im_par_t;
#define IM_PAR im_par_t

/* 0: the nameplate makes sense; otherwise the number of the first value that does not */
int im_nameplate_check(const IM_NAMEPLATE *n);
void im_base_init(IM_BASE *b, const IM_NAMEPLATE *n);
/* starting values of a standard motor with this nameplate, lm at the flux psi_k; u_err is a property of the inverter and is
 * not touched */
void im_par_typical(IM_PAR *p, const IM_BASE *b, float cosphi, float psi_k);
/* current that gives the flux psi, and flux that a constant current gives */
float im_magnetizing_current(const IM_PAR *p, float psi);
float im_magnetizing_flux(const IM_PAR *p, float i);
/* 1 if the values are possible for a motor between a few kW and a few hundred kW */
int im_par_plausible(const IM_PAR *p);

#endif
