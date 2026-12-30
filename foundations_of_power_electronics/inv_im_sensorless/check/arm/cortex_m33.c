/*
 * SPDX-License-Identifier: MIT
 * One run of plant.c on a Cortex-M33 that QEMU emulates, for check_arm.py: the C code of the control as on a microcontroller, the
 * simulated motor around it in double precision.
 *
 * CASE is a file with the arguments of simulate(): motor_t, load_t, supply_t, run_t, nameplate and inverter (double). Output:
 *   row <time in ms> <state> <speed> <estimated speed in 0.001 r/min> <angle error in 0.001 deg> <current in mA>
 *   change <time in us> <state>
 *   count <state> <samples> <mean> <largest>         instructions of im_drive_process(); the state is that before the call
 *   size <bytes of IM_DRIVE>
 */
#include <stdint.h>

#include "../plant.c"

#define N_STATES 9
#define ROWS 4000

__asm__(".section .rodata\n.balign 8\n.global run_data\nrun_data:\n.incbin \"" CASE "\"\n.balign 8\n.text\n");
extern const struct {
	motor_t motor;
	load_t load;
	supply_t supply;
	run_t run;
	double plate[6], inverter[7];
} run_data;

/* -icount: the time of QEMU goes on by the same step at every instruction, the SysTick timer measures it */
#define SYST_CSR (*(volatile uint32_t *)0xE000E010)
#define SYST_RVR (*(volatile uint32_t *)0xE000E014)
#define SYST_CVR (*(volatile uint32_t *)0xE000E018)
#define CPACR (*(volatile uint32_t *)0xE000ED88)

static uint32_t samples[N_STATES], largest[N_STATES], unit, empty;
static uint64_t sum[N_STATES];
static double out[ROWS*COLS], info[100], par[7];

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

static void number(double x)
{
	char b[14];
	const int32_t v = (int32_t)lround(x);
	uint32_t u = v < 0 ? 0u - (uint32_t)v : (uint32_t)v;
	int k = 13;

	b[k] = 0;
	do {
		b[--k] = (char)('0' + u % 10);
		u /= 10;
	} while (u);
	if (v < 0)
		b[--k] = '-';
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

/* the linker puts it in place of im_drive_process() in plant.c (--wrap) */
void __real_im_drive_process(IM_DRIVE *d, const IM_DRIVE_INPUT *in);
void __wrap_im_drive_process(IM_DRIVE *d, const IM_DRIVE_INPUT *in)
{
	const int s = d->state;
	uint32_t a, b;

	SYST_CVR = 0;
	a = SYST_CVR;
	__real_im_drive_process(d, in);
	b = SYST_CVR;
	a = (uint32_t)((uint64_t)(((a - b) & 0xffffffu) - empty)*1000u/unit);
	samples[s]++;
	sum[s] += a;
	if (a > largest[s])
		largest[s] = a;
}

int main(void)
{
	const int rows = simulate(&run_data.motor, &run_data.load, &run_data.supply, run_data.plate, run_data.inverter, &run_data.run, par, ROWS,
		out, info);
	int k;

	for (k = 0; k < rows; k++) {
		const double *o = out + COLS*k;
		text("row");
		number(o[0]*1e3);
		number(o[12]);
		number(o[1]*1e3);
		number(o[2]*1e3);
		number(o[5]*1e3);
		number(o[8]*1e3);
		text("\n");
	}
	for (k = 0; k < (int)info[2]; k++) {
		text("change");
		number(info[3 + 2*k]*1e6);
		number(info[4 + 2*k]);
		text("\n");
	}
	for (k = 0; k < N_STATES; k++)
		if (samples[k]) {
			text("count");
			number(k);
			number(samples[k]);
			number((double)sum[k]/samples[k]);
			number(largest[k]);
			text("\n");
		}
	text("size");
	number(sizeof(IM_DRIVE));
	text("\n");
	return rows > 0;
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
