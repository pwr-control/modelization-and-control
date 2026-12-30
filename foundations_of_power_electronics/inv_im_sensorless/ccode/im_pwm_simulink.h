/*
 * SPDX-License-Identifier: MIT
 * PWM timer of the microcontroller for a C Caller block of Simulink, called at every step of the power stage: symmetrical
 * carrier, duty cycles loaded at both ends of it, dead time. Only for the simulation.
 */
#ifndef _IM_PWM_SIMULINK_
#define _IM_PWM_SIMULINK_

/* gates, 1: on. Order of the bridges of the library: Q1, Q2 upper and lower switch of the phase u, then v, then w */
typedef struct im_pwm_output_s {
	float	q1;
	float	q2;
	float	q3;
	float	q4;
	float	q5;
	float	q6;
} im_pwm_output_t;
#define IM_PWM_OUTPUT im_pwm_output_t

/* n_half: steps in half a period of the carrier, that is between two samples of the control; n_dead: steps of the dead time */
IM_PWM_OUTPUT im_pwm_process_simulink(unsigned char reset, float duty_u, float duty_v, float duty_w, float pwm_on,
		float n_half, float n_dead);

#endif
