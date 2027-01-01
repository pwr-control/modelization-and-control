/*
 * SPDX-License-Identifier: MIT
 * Sensorless drive of a permanent magnet synchronous machine: from phase currents and DC link voltage to the duty cycles.
 *
 * psm_drive_process() is the task of the control: the TRGO of the PWM timer starts it at both ends of the carrier, where the
 * currents are sampled; the duty cycles it returns are applied from the next TRGO.
 *
 * With the injection (settings.injection = 1), which works down to zero speed:
 *   OFF -> LISTEN -> turns, whichever way      -> CLOSED
 *                 -> at rest                   -> INJECT           -> CLOSED
 * With an imposed current (settings.injection = 0), which needs no saliency:
 *   OFF -> LISTEN -> turns forwards            -> CLOSED
 *                 -> turns slowly              -> IMPOSED          -> CLOSED
 *                 -> at rest                   -> ALIGN -> IMPOSED -> CLOSED
 *                 -> turns backwards           -> BRAKE -> IMPOSED -> CLOSED
 * Rotor lost or DC link too low                -> PAUSE -> LISTEN ...
 *
 * The observer is the adaptive one of psm_obsv.h (settings.observer = 0) or bemf_obsv_ipm of the library (1). The second has its own
 * injection, and in INJECT its own way to find the magnets; the rest of the control is the same.
 */
#ifndef _PSM_DRIVE_
#define _PSM_DRIVE_

#include <bemf_obsv_ipm.h>		/* of the library */
#include <psm_inject.h>
#include <psm_listen.h>
#include <psm_machine.h>
#include <psm_obsv.h>
#include <psm_vec.h>

enum psm_state_e {
	PSM_OFF = 0,			/* inverter off, no command to run */
	PSM_LISTEN = 1,			/* current kept at zero: the voltage is the back-EMF; which way and how fast does the rotor turn? */
	PSM_BRAKE = 2,			/* the rotor turns backwards: torque against it */
	PSM_ALIGN = 3,			/* rotor at rest: an imposed current turns the magnets to the axis of the phase u */
	PSM_IMPOSED = 4,		/* the imposed current turns faster and faster, the rotor follows it */
	PSM_INJECT = 5,			/* rotor at rest: the injection finds the axis of the magnets, a little torque tells north from south */
	PSM_CLOSED = 6,			/* control of speed and current in the frame of the observer */
	PSM_PAUSE = 7,			/* inverter off for a moment, then the sequence starts again */
	PSM_FAULT = 8			/* inverter off until the reset */
};

enum psm_fault_e {
	PSM_FAULT_NONE = 0,		/* 1 to 7: value of the data that makes no sense, in the order of psm_data_t */
	PSM_FAULT_CURRENT = 10,	/* current above i_trip */
	PSM_FAULT_VOLTAGE = 11,	/* DC link too high */
	PSM_FAULT_START = 12,	/* too many attempts */
	PSM_FAULT_MACHINE = 13	/* not the machine of the data: wrong flux or resistance, a wire missing */
};

/* the inverter: values of the design */
typedef struct psm_inverter_s {
	float	ts;				/* time between two samples [s] */
	float	i_max;			/* largest current, peak of a phase [A] */
	float	i_trip;			/* [A] */
	float	t_dead;			/* dead time [s] */
	float	r_on;			/* resistance of the devices [ohm] */
	float	i_zero;			/* below this current the error is proportional to the current [A] */
	float	m_max;			/* largest duty cycle of the modulator, the smallest is 1 - m_max */
	float	udc_low;		/* below, the inverter goes off [V] */
	float	udc_back;		/* above, it starts again [V] */
	float	udc_max;		/* [V] */
	float	udc_hold;		/* when the source fails the rotor holds the DC link near this voltage [V] */
	float	udc_top;		/* when the source does not take the power of the generator, no braking torque above this voltage [V] */
	float	udc_span;		/* the limit of the current is reached this much above udc_hold and below udc_top [V] */
	float	p_back;			/* power that may go back to the DC link [W]: 0 with a diode rectifier */
} psm_inverter_t;
#define PSM_INVERTER psm_inverter_t

/* control: per unit of the machine, seconds; speed of the observer in rad/s */
typedef struct psm_settings_s {
	/* reference */
	float	ramp;			/* of the speed reference [pu/s] */
	float	i_max;			/* limit of the current, below that of the inverter */
	float	i_weak;			/* largest current against the magnets when the voltage is not enough */
	int		injection;		/* 1: start and low speed with the injection, 0: with the imposed current */
	int		observer;		/* 0: psm_obsv, 1: bemf_obsv_ipm of the library, always with the injection */
	/* imposed current */
	float	i_start;		/* its amplitude */
	float	t_align;		/* for the rotor to come to rest on the axis [s]: 0.6 to 3 times this value */
	float	a_start;		/* acceleration of the imposed current [pu/s] */
	float	k_theta;		/* damping: the imposed current is set back by k_theta times the excess of speed of the rotor [s] */
	float	w_release;		/* from this speed on the observer follows the back-EMF, no longer the imposed current */
	float	w_hold;			/* speed of the imposed current until the loop closes */
	float	w_low;			/* lowest speed in closed loop */
	/* injection */
	float	u_inject;		/* amplitude of the voltage: more if the saliency is small */
	float	f_inject;		/* its frequency [Hz] */
	float	i_push;			/* current that turns the rotor a little, to tell north from south */
	float	w_1, w_2;		/* angle from the injection below w_1, from the back-EMF above w_2 */
	/* regulators */
	float	f_current;		/* bandwidth of the current [Hz]; with the injection a tenth of its frequency */
	float	kp_w, ki_w;		/* speed */
	float	f_speed;		/* filter of the speed [Hz] */
	float	ki_weak;		/* field weakening [1/s] */
	float	u_margin;		/* share of the available voltage that the control uses */
	/* observer psm_obsv */
	float	w_i;			/* bandwidth of the current [rad/s] */
	float	w_chi;			/* of the auxiliary variable [rad/s] */
	float	w_gamma;		/* of the speed [rad/s] */
	float	k_psi;			/* correction of the flux; the loop is stable below 0.74 (note) */
	float	w_emf;			/* alignment of the frame on the back-EMF, natural frequency [rad/s] */
	float	w_follow;		/* on the imposed current [rad/s] */
	float	w_saliency;		/* on the injection, for both observers [rad/s] */
	/* observer bemf_obsv_ipm */
	float	fb_p;			/* feedback of the flux */
	float	fb_comp;		/* 1: the angle that fb_p adds is given back, 0: it is not */
	float	w_pll;			/* poles of its PLL: this value and four times as much [rad/s] */
	/* supervision */
	float	quality;		/* smallest quality of the measured speed */
	float	w_min;			/* below this speed the rotor is taken as still */
	float	t_brake;		/* longest brake [s] */
	float	t_lost;			/* speed or flux missing for this time: lost; the observer has found them for this time: start over [s] */
	int		n_tries;		/* attempts before the fault */
} psm_settings_t;
#define PSM_SETTINGS psm_settings_t

typedef struct psm_drive_input_s {
	float			i_u, i_v, i_w;	/* into the machine [A] */
	float			u_dc;			/* [V] */
	float			n_ref;			/* [r/min] */
	unsigned char	run;
} psm_drive_input_t;
#define PSM_DRIVE_INPUT psm_drive_input_t

typedef struct psm_drive_s {
	/* data */
	PSM_DATA		data;
	PSM_INVERTER	inv;
	PSM_SETTINGS	set;
	PSM_BASE		base;
	PSM_PAR			par;
	float			h;				/* time between two samples [pu] */
	/* parts */
	PSM_LISTEN_T	listen;
	PSM_OBSV		obsv;
	/* sequence */
	int				state;
	int				fault;
	int				tries;
	float			t;				/* time in this state [s] */
	float			t_lost, t_good;
	float			w_seen;			/* speed found by LISTEN [pu] */
	float			psi_seen;		/* flux of the magnets found by LISTEN [pu], 0 if the rotor was too slow */
	PSM_VEC			u_sum;			/* ALIGN: voltage and current with the rotor still */
	PSM_VEC			i_sum;
	int				n_sum;
	/* references and regulators */
	float			w_ref;
	float			w;				/* speed of the observer, filtered [pu] */
	float			w_hat;			/* the same without the part of the alignment: the rotor that swings behind an imposed current */
	float			w_imposed;		/* imposed current: speed, angle, angle set back by the damping */
	float			angle, angle_i;
	PSM_VEC			i_ref;
	PSM_VEC			i_int;			/* integrators of the current regulators */
	float			w_emf;			/* LISTEN: speed at which the integrator turns [pu] */
	int				n_listen;
	float			w_int;
	float			id_weak;
	float			u_hf, u_hf1;	/* voltage of the injection for this sample, and in u1 */
	float			travel;			/* INJECT: angle turned by the rotor during the push [rad] */
	float			n_push;			/* INJECT: samples of the push; means of speed, back-EMF along q, their products */
	float			mean_w, mean_e, mean_ww, mean_we;
	/* signals */
	PSM_VEC			i, i1;			/* current at this sample and at the last one [pu] */
	PSM_VEC			u1, u2;			/* voltage computed at the last sample (applied from this one) and before it [pu] */
	float			u_lim;			/* voltage that the inverter can give [pu] */
	float			u_mean;			/* the same without the ripple of the DC link */
	/* output */
	float			duty[3];
	int				pwm_on;
	float			n_hat;			/* estimated speed [r/min] */
	float			torque_hat;		/* [Nm] */
	/* parts with long arrays: at the end, so that the processor reaches the rest in one instruction */
	PSM_INJECT_T	inject;
	BEMF_OBSV_IPM	bemf;
} psm_drive_t;
#define PSM_DRIVE psm_drive_t

/* t_mech: time from rest to the rated speed with the rated torque, machine and load [s]; within a factor of two it is enough */
void psm_settings_default(PSM_SETTINGS *s, float t_mech, float omega_b);
void psm_drive_init(PSM_DRIVE *d, const PSM_DATA *data, const PSM_INVERTER *inv, const PSM_SETTINGS *set);
void psm_drive_process(PSM_DRIVE *d, const PSM_DRIVE_INPUT *in);

#endif
