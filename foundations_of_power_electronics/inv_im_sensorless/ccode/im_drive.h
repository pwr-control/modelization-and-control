/*
 * SPDX-License-Identifier: MIT
 * Sensorless drive of a fan with a standard induction motor: from phase currents and DC link voltage to the duty cycles.
 *
 * The user writes the nameplate of the motor and nothing else. im_drive_process() is called at every sample of the currents
 * (both ends of the PWM carrier); the duty cycles it returns are applied from the next sample.
 *
 *   OFF -> LISTEN -> at rest                    -> BRAKE           -> IMPOSED -> CLOSED
 *                 -> turns backward or slowly   -> BRAKE -> LISTEN -> IMPOSED -> CLOSED     (BRAKE again if it still turns)
 *                 -> turns forward              -> FLUX                       -> CLOSED
 *                 -> at rest, parameters asked  -> IDENT -> PAUSE  -> LISTEN ...
 *   flux lost, stall, DC link too low           -> PAUSE           -> LISTEN ...
 */
#ifndef _IM_DRIVE_
#define _IM_DRIVE_

#include <im_ident.h>
#include <im_listen.h>
#include <im_motor.h>
#include <im_obsv.h>
#include <im_vec.h>

enum im_state_e {
	IM_OFF = 0,				/* inverter off, no command to run */
	IM_LISTEN = 1,			/* constant current: which way and how fast does the rotor turn? */
	IM_IDENT = 2,			/* measurement of the parameters, rotor at rest */
	IM_FLUX = 3,			/* the rotor turns forward: current along the flux until the motor is magnetized */
	IM_BRAKE = 4,			/* constant current: stops the rotor; at the end the resistance of the stator is measured */
	IM_IMPOSED = 5,			/* current that turns with an imposed frequency: start from rest */
	IM_CLOSED = 6,			/* control of speed, flux and current in the frame of the estimated flux */
	IM_PAUSE = 7,			/* inverter off until the flux has decayed, then the sequence starts again */
	IM_FAULT = 8			/* inverter off until the reset */
};

enum im_fault_e {
	IM_FAULT_NONE = 0,		/* 1 to 6: value of the nameplate that makes no sense, in the order of im_nameplate_t */
	IM_FAULT_CURRENT = 10,	/* current above i_trip */
	IM_FAULT_VOLTAGE = 11,	/* DC link too high */
	IM_FAULT_START = 12,	/* too many attempts */
	IM_FAULT_MOTOR = 13		/* not the motor of the nameplate: star instead of delta or the other way round, a wire missing */
};

/* the inverter: values of the design, the same for every motor */
typedef struct im_inverter_s {
	float	ts;				/* time between two samples [s] */
	float	i_max;			/* largest current, peak of a phase [A] */
	float	i_trip;			/* [A] */
	float	u_err;			/* voltage lost in a phase: dead time*frequency*DC link voltage + threshold of the devices [V] */
	float	r_on;			/* resistance of the devices [ohm] */
	float	i_zero;			/* below this current the error is proportional to the current [A] */
	float	udc_max;		/* [V] */
} im_inverter_t;
#define IM_INVERTER im_inverter_t

/* control: per unit of the motor, seconds */
typedef struct im_settings_s {
	/* reference */
	float	ramp;			/* of the speed reference [pu/s] */
	float	psi_ref;		/* rotor flux */
	float	i_max;			/* limit of the current, below that of the inverter */
	/* start */
	float	i_listen;		/* constant current while the speed is measured */
	float	i_flux;			/* current along the flux to magnetize a rotor that turns */
	float	t_flux;			/* longest time for it */
	float	i_brake;		/* constant current of the brake */
	float	t_brake;		/* time of the brake with the rotor at rest */
	float	k_brake;		/* and longer by this times the square of the speed */
	int		n_brakes;		/* if the rotor still turns after so many times, the start goes on */
	float	i_start;		/* imposed current */
	float	a_start;		/* acceleration of the imposed frequency [pu/s] */
	float	w_switch;		/* speed at which the control closes the loop */
	/* regulators */
	float	f_current;		/* bandwidth of the current [Hz] */
	float	kp_w, ki_w;		/* speed */
	float	kp_psi, ki_psi;	/* flux */
	float	u_margin;		/* share of the available voltage that the control uses */
	float	p_brake;		/* power that may go back to the DC link while the fan slows down */
	/* observer */
	float	g;				/* correction of the flux */
	float	f_pll;			/* [Hz] */
	float	d_pll;			/* damping */
	float	f_speed;		/* filter of the speed [Hz] */
	float	w_max;			/* limit of the estimated speed */
	/* supervision */
	float	quality;		/* smallest quality of the measured speed */
	float	w_min;			/* below this speed the rotor is taken as still */
	float	t_lost;			/* flux or speed missing for this time: lost */
	int		n_tries;		/* attempts before the fault */
	float	udc_low;		/* of sqrt(2)*u_nom: below, the inverter goes off */
	float	udc_back;		/* of sqrt(2)*u_nom: above, it starts again */
} im_settings_t;
#define IM_SETTINGS im_settings_t

typedef struct im_drive_input_s {
	float			i_u, i_v, i_w;	/* [A] */
	float			u_dc;			/* [V] */
	float			n_ref;			/* [r/min] */
	unsigned char	run;
	unsigned char	identify;		/* 1: measure the parameters at the first start with the rotor at rest */
} im_drive_input_t;
#define IM_DRIVE_INPUT im_drive_input_t

typedef struct im_drive_s {
	/* data */
	IM_NAMEPLATE	plate;
	IM_INVERTER		inv;
	IM_SETTINGS		set;
	IM_BASE			base;
	IM_PAR			par;
	/* parts */
	IM_LISTEN_T		listen;
	IM_IDENT_T		ident;
	IM_OBSV			obsv;
	/* sequence */
	int				state;
	int				fault;
	int				tries;
	int				identified;		/* 0: values of a standard motor, 1: measured, -1: measurement not accepted */
	float			t;				/* time in this state [s] */
	float			t_state;		/* length of BRAKE; shortest time in OFF and in PAUSE [s] */
	float			t_lost;
	float			w_seen;			/* speed found by LISTEN [pu], 0 at rest */
	float			i_dc;			/* constant current in LISTEN [pu] */
	float			leakage;		/* leakage inductance seen by LISTEN with the rotor at rest [pu], 0 if not measured */
	int				brakes;			/* times that the rotor was braked in this start */
	float			u_sum;			/* voltage at the end of the brake */
	int				n_sum;
	/* references and regulators */
	float			w_ref;
	float			angle, w_imposed;	/* imposed current */
	IM_VEC			i_ref;
	IM_VEC			i_old;			/* reference at the change of state */
	IM_VEC			i_int;			/* integrator of the current regulators */
	float			w_int;
	float			psi_int;
	float			psi_max;		/* limit given by the voltage */
	float			psi_ref;
	/* signals */
	IM_VEC			i;				/* [pu] */
	IM_VEC			u1, u2;			/* voltage computed at the last sample (applied from this one) and before it [pu] */
	float			u_lim;			/* [pu] */
	/* output */
	float			duty[3];
	int				pwm_on;
	float			n_hat;			/* estimated speed of the shaft [r/min] */
	float			torque_hat;		/* [Nm] */
} im_drive_t;
#define IM_DRIVE im_drive_t

void im_settings_default(IM_SETTINGS *s);
/* settings: 0 for the default ones */
void im_drive_init(IM_DRIVE *d, const IM_NAMEPLATE *plate, const IM_INVERTER *inv, const IM_SETTINGS *set);
/* parameters measured before, for example read from the memory of the inverter */
void im_drive_set_par(IM_DRIVE *d, const IM_PAR *p);
void im_drive_process(IM_DRIVE *d, const IM_DRIVE_INPUT *in);

#endif
