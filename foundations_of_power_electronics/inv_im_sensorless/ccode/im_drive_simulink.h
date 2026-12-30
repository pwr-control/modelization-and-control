/*
 * SPDX-License-Identifier: MIT
 * im_drive_process() for a C Caller block of Simulink. One instance; at the reset (first sample of a simulation) the
 * parameters are loaded and everything starts as new. The control itself is in im_drive.[ch], the same files for the
 * microcontroller.
 */
#ifndef _IM_DRIVE_SIMULINK_
#define _IM_DRIVE_SIMULINK_

typedef struct im_drive_output_s {
	float	duty_u;				/* duty cycles, applied from the next sample */
	float	duty_v;
	float	duty_w;
	float	pwm_on;				/* 0: all the switches off */
	float	state;				/* im_state_e */
	float	fault;				/* im_fault_e */
	float	identified;			/* 1: parameters measured, 0: values of a standard motor, -1: measurement not accepted */
	float	n_ref;				/* reference after the ramp [r/min] */
	float	n_hat;				/* estimated speed [r/min] */
	float	torque_hat;			/* [Nm] */
	float	theta_hat;			/* angle of the rotor flux [rad] */
	float	psi_ref;			/* rotor flux [pu] */
	float	psi_hat;
	float	i_d_ref;			/* current in the frame of the flux [pu] */
	float	i_q_ref;
	float	i_d;
	float	i_q;
	float	u;					/* amplitude of the voltage [pu] */
	float	rs;					/* parameters in use [pu] */
	float	lsigma;
	float	rr;
	float	lm;
} im_drive_output_t;
#define IM_DRIVE_OUTPUT im_drive_output_t

/* plate: p_nom [W], u_nom [V], i_nom [A], f_nom [Hz], n_nom [r/min], cosphi
 * inverter: the 7 values of im_inverter_t; settings: the 31 values of im_settings_t; both in the order of the structure */
IM_DRIVE_OUTPUT im_drive_process_simulink(unsigned char reset, unsigned char run, unsigned char identify, float n_ref,
		float i_u, float i_v, float i_w, float u_dc, const float *plate, const float *inverter, const float *settings);

#endif
