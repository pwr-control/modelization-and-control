/*
 * SPDX-License-Identifier: MIT
 * What plant.c writes down of a run on the PC for cortex_m33.c: the memory of the control before the first of these samples, then for each
 * sample its inputs (i_u, i_v, i_w, u_dc, n_ref, run) and its results (the three duty cycles and the state).
 */
#ifndef TRACE_H
#define TRACE_H

#include <psm_drive.h>

#define TRACE_SAMPLES 400
#define TRACE_VALUES 10

typedef struct {
	PSM_DRIVE before;
	float sample[TRACE_SAMPLES][TRACE_VALUES];
} trace_t;

#endif
