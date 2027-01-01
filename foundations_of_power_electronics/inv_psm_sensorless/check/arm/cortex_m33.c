/*
 * SPDX-License-Identifier: MIT
 * The C code of the control on a Cortex-M33 that QEMU emulates, for check_arm.py: it gets, sample after sample, the same inputs as in a
 * run on the PC. There is no machine that answers to it, so a difference in the last digit would grow without end (the integrators of
 * the current regulators): every TRACE_SAMPLES samples the control goes on from the memory that it had on the PC.
 *
 * DATA is a file with PSM_DATA, PSM_INVERTER, PSM_SETTINGS, the number of samples and the trace_t of plant.c. Output:
 *   other <samples with another state>
 *   duty <largest difference of a duty cycle in 1e-9>
 *   count <state> <samples> <mean> <largest>         instructions of psm_drive_process(); the state is that before the call
 *   size <bytes of PSM_DRIVE> <of its part BEMF_OBSV_IPM>
 */
#include <stdint.h>

#include "trace.h"

#define N_STATES 9

__asm__(".section .rodata\n.balign 8\n.global run_data\nrun_data:\n.incbin \"" DATA "\"\n.balign 8\n.text\n");
extern const struct {
	PSM_DATA data;
	PSM_INVERTER inverter;
	PSM_SETTINGS settings;
	int32_t n;
	trace_t trace[];
} run_data;

/* -icount: the time of QEMU goes on by the same step at every instruction, the SysTick timer measures it */
#define SYST_CSR (*(volatile uint32_t *)0xE000E010)
#define SYST_RVR (*(volatile uint32_t *)0xE000E014)
#define SYST_CVR (*(volatile uint32_t *)0xE000E018)
#define CPACR (*(volatile uint32_t *)0xE000ED88)

static uint32_t samples[N_STATES], largest[N_STATES], unit, empty;
static uint64_t sum[N_STATES];
static PSM_DRIVE drive;

static int semihosting(int op, const void *arg)
{
	register int r0 __asm__("r0") = op;
	register const void *r1 __asm__("r1") = arg;
	__asm__ volatile("bkpt 0xab" : "+r"(r0) : "r"(r1) : "memory");
	return r0;
}

static void text(const char *s)
{
	semihosting(4, s);
}

static void number(uint32_t u)
{
	char b[14];
	int k = 13;

	b[k] = 0;
	do {
		b[--k] = (char)('0' + u % 10);
		u /= 10;
	} while (u);
	b[--k] = ' ';
	text(b + k);
}

__attribute__((noinline)) static uint32_t ticks_of_nothing(void)
{
	uint32_t a, b;

	SYST_CVR = 0;
	a = SYST_CVR;
	b = SYST_CVR;
	return (a - b) & 0xffffffu;
}

__attribute__((noinline)) static uint32_t ticks_of_1000_nops(void)
{
	uint32_t a, b;

	SYST_CVR = 0;
	a = SYST_CVR;
	__asm__ volatile(".rept 1000\n nop\n .endr");
	b = SYST_CVR;
	return (a - b) & 0xffffffu;
}

static void sample(const float *x)
{
	const PSM_DRIVE_INPUT in = {x[0], x[1], x[2], x[3], x[4], x[5] > 0.5f};
	const int s = drive.state;
	uint32_t a, b;

	SYST_CVR = 0;
	a = SYST_CVR;
	psm_drive_process(&drive, &in);
	b = SYST_CVR;
	a = (uint32_t)((uint64_t)(((a - b) & 0xffffffu) - empty)*1000u/unit);
	samples[s]++;
	sum[s] += a;
	if (a > largest[s])
		largest[s] = a;
}

int main(void)
{
	uint32_t other = 0;
	float d = 0.0f;
	int32_t k;
	int j;

	psm_drive_init(&drive, &run_data.data, &run_data.inverter, &run_data.settings);
	for (k = 0; k < run_data.n; k++) {
		const trace_t *t = &run_data.trace[k/TRACE_SAMPLES];
		const float *x = t->sample[k % TRACE_SAMPLES];

		if (k > 0 && k % TRACE_SAMPLES == 0)
			drive = t->before;
		sample(x);
		for (j = 0; j < 3; j++)
			d = fmaxf(d, fabsf(drive.duty[j] - x[6 + j]));
		other += drive.state != (int)x[9];
	}
	text("other");
	number(other);
	text("\nduty");
	number((uint32_t)(1.0e9f*d));
	text("\n");
	for (k = 0; k < N_STATES; k++)
		if (samples[k]) {
			text("count");
			number((uint32_t)k);
			number(samples[k]);
			number((uint32_t)(sum[k]/samples[k]));
			number(largest[k]);
			text("\n");
		}
	text("size");
	number(sizeof(PSM_DRIVE));
	number(sizeof(BEMF_OBSV_IPM));
	text("\n");
	return 1;
}

extern uint32_t data_load[], data_start[], data_end[], bss_start[], bss_end[], stack_top[];

static void stop(int ok)
{
	const uint32_t e[2] = {0x20026, ok ? 0 : 1};		/* end of the program */

	semihosting(0x20, e);
	for (;;)
		;
}

static void fault(void)
{
	text("fault\n");
	stop(0);
}

__attribute__((used)) static void start(void)
{
	uint32_t *s = data_load, *d;

	CPACR |= 0xfu << 20;		/* floating point unit on */
	__asm__ volatile("dsb\n isb");
	for (d = data_start; d < data_end; d++)
		*d = *s++;
	for (d = bss_start; d < bss_end; d++)
		*d = 0;
	SYST_RVR = 0xffffffu;
	SYST_CVR = 0;
	SYST_CSR = 5;
	empty = ticks_of_nothing();
	unit = ticks_of_1000_nops() - empty;
	stop(main());
}

__attribute__((section(".vectors"), used)) static const void *const vectors[] = {
	stack_top, start, fault, fault, fault, fault, fault, fault
};
