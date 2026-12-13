// Linked into the reference harness in place of the C math library's transcendental functions
// (build.ps1 renames the calls with /D). Records every call so the port can replay the exact
// same results, which isolates its own arithmetic from libm differences.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static FILE *out;

static uint64_t bits(double x)
{
	uint64_t b;
	memcpy(&b, &x, sizeof(b));
	return b;
}

static void record(char name, double a, double b, double result)
{
	if(!out){
		out = fopen(getenv("CP_MATHLOG"), "w");
		if(!out) abort();
	}
	fprintf(out, "%c %016llx %016llx %016llx\n", name, (unsigned long long)bits(a), (unsigned long long)bits(b), (unsigned long long)bits(result));
}

double logcos(double x){ double r = cos(x); record('c', x, 0, r); return r; }
double logsin(double x){ double r = sin(x); record('s', x, 0, r); return r; }
double logpow(double x, double y){ double r = pow(x, y); record('p', x, y, r); return r; }
double logexp(double x){ double r = exp(x); record('e', x, 0, r); return r; }
double logacos(double x){ double r = acos(x); record('o', x, 0, r); return r; }
double logatan2(double y, double x){ double r = atan2(y, x); record('a', y, x, r); return r; }
