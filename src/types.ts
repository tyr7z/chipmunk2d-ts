// The scalar helpers reproduce the C macros exactly, including their NaN and signed-zero
// behavior, so simulations stay bit-identical to the reference implementation.
// Math.max/Math.min/Math.abs differ from them on those inputs.

declare const console: { warn(...args: unknown[]): void };

/** Smallest positive normalized double (C's DBL_MIN), used to avoid division by zero. */
export const CPFLOAT_MIN = 2.2250738585072014e-308;

export type HashValue = number;
export type CollisionID = number;
export type CollisionType = number;
export type Group = number;
export type Bitmask = number;
export type Timestamp = number;

/** Value for a shape filter group that collides with every other group. */
export const NO_GROUP: Group = 0;
/** Value for a shape filter category or mask that includes every category. */
export const ALL_CATEGORIES: Bitmask = 0xffffffff;
/** Collision type that matches any other collision type in wildcard handlers. */
export const WILDCARD_COLLISION_TYPE: CollisionType = -1;

export function fmax(a: number, b: number): number {
	return a > b ? a : b;
}

export function fmin(a: number, b: number): number {
	return a < b ? a : b;
}

export function fabs(f: number): number {
	return f < 0 ? -f : f;
}

export function fclamp(f: number, min: number, max: number): number {
	return fmin(fmax(f, min), max);
}

export function fclamp01(f: number): number {
	return fmax(0, fmin(f, 1));
}

/** Linearly interpolate (or extrapolate) between f1 and f2 by t percent. */
export function flerp(f1: number, f2: number, t: number): number {
	return f1 * (1 - t) + f2 * t;
}

/** Linearly interpolate from f1 to f2 by no more than d. */
export function flerpconst(f1: number, f2: number, d: number): number {
	return f1 + fclamp(f2 - f1, -d, d);
}

/** Failure of a check whose violation would corrupt the simulation (cpAssertHard). */
export function assertHard(condition: boolean, message: string): asserts condition {
	if (!condition) throw new Error(`Chipmunk error: ${message}`);
}

/** Failure of a usage check that the C library performs in debug builds (cpAssertSoft). */
export function assertSoft(condition: boolean, message: string): asserts condition {
	if (!condition) throw new Error(`Chipmunk error: ${message}`);
}

/** Suspicious but recoverable usage (cpAssertWarn). */
export function assertWarn(condition: boolean, message: string): void {
	if (!condition) console.warn(`Chipmunk warning: ${message}`);
}

/**
 * Corrects 10% of the error every 1/60th of a second: pow(1 - 0.1, 60), computed from the
 * single precision literals the C library uses.
 */
export const DEFAULT_ERROR_BIAS = Math.pow(Math.fround(1 - Math.fround(0.1)), 60);
