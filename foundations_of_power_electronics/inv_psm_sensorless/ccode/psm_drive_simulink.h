/*
 * SPDX-License-Identifier: MIT
 * psm_drive_process() for a C Caller block of Simulink. One instance; at the reset (first TRGO of a simulation) the parameters are
 * loaded and everything starts as new. The control itself is in psm_drive.[ch], the same files for the microcontroller.
 */
#ifndef _PSM_DRIVE_SIMULINK_
#define _PSM_DRIVE_SIMULINK_

typedef struct psm_drive_output_s {
	float	duty_u;				/* duty cycles, applied from the next TRGO */
	float	duty_v;
	float	duty_w;
	float	pwm_on;				/* 0: all the switches off */
	float	state;				/* psm_state_e */
	float	fault;				/* psm_fault_e */
	float	n_ref;				/* reference after the ramp [r/min] */
	float	n_hat;				/* estimated speed [r/min] */
	float	n_adapt;			/* the state of the adaptive observer alone, without the part of the alignment [r/min] */
	float	torque_hat;			/* [Nm] */
	float	theta_hat;			/* angle of the magnets [rad] */
	float	psi_hat;			/* active flux [pu] */
	float	i_d_ref;			/* current in the frame of the magnets [pu] */
	float	i_q_ref;
	float	i_d;
	float	i_q;
	float	u;					/* amplitude of the voltage [pu] */
	float	u_lim;				/* voltage that the inverter can give [pu] */
	float	rs;					/* parameters in use [pu] */
	float	psi_m;
} psm_drive_output_t;
#define PSM_DRIVE_OUTPUT psm_drive_output_t

/* data: the 7 values of psm_data_t; inverter: the 14 values of psm_inverter_t; settings: the 38 values of psm_settings_t; all in the
 * order of the structure */
PSM_DRIVE_OUTPUT psm_drive_process_simulink(unsigned char reset, unsigned char run, float n_ref, float i_u, float i_v, float i_w,
		float u_dc, const float *data, const float *inverter, const float *settings);

#endif
