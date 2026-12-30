/*
 * SPDX-License-Identifier: MIT
 * PWM timer of the microcontroller for the simulation: see im_pwm_simulink.h.
 */
#include <math.h>

#include <im_pwm_simulink.h>

static int step;				/* in this half of the period */
static int second_half;
static int on;
static int n_on[3];				/* steps with the upper switch on in this half */
static float rest[3];			/* part of a step still to give: the mean voltage is right although a step is long */
static int upper[3];			/* command of the leg, -1 none */
static int wait_steps[3];		/* left of the dead time */

IM_PWM_OUTPUT im_pwm_process_simulink(unsigned char reset, float duty_u, float duty_v, float duty_w, float pwm_on,
		float n_half, float n_dead)
{
	const float duty[3] = {duty_u, duty_v, duty_w};
	const int n = (int)(n_half + 0.5f);
	float gate[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
	IM_PWM_OUTPUT out;
	int k;

	if (reset) {
		step = 0;
		second_half = 0;
		for (k = 0; k < 3; k++) {
			rest[k] = 0.0f;
			upper[k] = -1;
			wait_steps[k] = 0;
		}
	}
	if (step == 0) {
		on = pwm_on > 0.5f;
		for (k = 0; k < 3; k++) {
			const float x = duty[k]*n_half + rest[k];
			n_on[k] = (int)floorf(x + 0.5f);
			rest[k] = x - (float)n_on[k];
		}
	}
	for (k = 0; k < 3; k++) {
		/* upper switch on around the end of the second half, the valley of the carrier */
		const int up = second_half ? step >= n - n_on[k] : step < n_on[k];

		if (!on) {
			upper[k] = -1;
			continue;
		}
		if (up != upper[k]) {
			upper[k] = up;
			wait_steps[k] = (int)(n_dead + 0.5f);
		}
		if (wait_steps[k] > 0)
			wait_steps[k]--;
		else
			gate[2*k + 1 - up] = 1.0f;
	}
	if (++step >= n) {
		step = 0;
		second_half = !second_half;
	}
	out.q1 = gate[0];
	out.q2 = gate[1];
	out.q3 = gate[2];
	out.q4 = gate[3];
	out.q5 = gate[4];
	out.q6 = gate[5];
	return out;
}
