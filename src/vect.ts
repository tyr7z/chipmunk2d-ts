import { CPFLOAT_MIN, fclamp, fclamp01, fmin } from './types.js';

/** Chipmunk's 2D vector type. Vectors are immutable; every operation returns a new one. */
export interface Vect {
	readonly x: number;
	readonly y: number;
}

/** Convenience constructor for Vect values. */
export function v(x: number, y: number): Vect {
	return { x, y };
}

/** Constant for the zero vector. */
export const vzero: Vect = Object.freeze(v(0, 0));

/** Check if two vectors are equal. (Be careful when comparing floating point numbers!) */
export function veql(v1: Vect, v2: Vect): boolean {
	return v1.x === v2.x && v1.y === v2.y;
}

export function vadd(v1: Vect, v2: Vect): Vect {
	return v(v1.x + v2.x, v1.y + v2.y);
}

export function vsub(v1: Vect, v2: Vect): Vect {
	return v(v1.x - v2.x, v1.y - v2.y);
}

export function vneg(a: Vect): Vect {
	return v(-a.x, -a.y);
}

/** Scalar multiplication. */
export function vmult(a: Vect, s: number): Vect {
	return v(a.x * s, a.y * s);
}

export function vdot(v1: Vect, v2: Vect): number {
	return v1.x * v2.x + v1.y * v2.y;
}

/** 2D vector cross product analog: the z component of the 3D cross product. */
export function vcross(v1: Vect, v2: Vect): number {
	return v1.x * v2.y - v1.y * v2.x;
}

/** Returns a perpendicular vector. (90 degree rotation) */
export function vperp(a: Vect): Vect {
	return v(-a.y, a.x);
}

/** Returns a perpendicular vector. (-90 degree rotation) */
export function vrperp(a: Vect): Vect {
	return v(a.y, -a.x);
}

/** Returns the vector projection of v1 onto v2. */
export function vproject(v1: Vect, v2: Vect): Vect {
	return vmult(v2, vdot(v1, v2) / vdot(v2, v2));
}

/** Returns the unit length vector for the given angle (in radians). */
export function vforangle(a: number): Vect {
	return v(Math.cos(a), Math.sin(a));
}

/** Returns the angular direction v is pointing in (in radians). */
export function vtoangle(a: Vect): number {
	return Math.atan2(a.y, a.x);
}

/** Uses complex number multiplication to rotate v1 by v2. Scaling will occur if v1 is not a unit vector. */
export function vrotate(v1: Vect, v2: Vect): Vect {
	return v(v1.x * v2.x - v1.y * v2.y, v1.x * v2.y + v1.y * v2.x);
}

/** Inverse of vrotate(). */
export function vunrotate(v1: Vect, v2: Vect): Vect {
	return v(v1.x * v2.x + v1.y * v2.y, v1.y * v2.x - v1.x * v2.y);
}

export function vlengthsq(a: Vect): number {
	return vdot(a, a);
}

export function vlength(a: Vect): number {
	return Math.sqrt(vdot(a, a));
}

/** Linearly interpolate between v1 and v2. */
export function vlerp(v1: Vect, v2: Vect, t: number): Vect {
	return vadd(vmult(v1, 1 - t), vmult(v2, t));
}

/** Returns a normalized copy of a. The zero vector normalizes to zero instead of NaN. */
export function vnormalize(a: Vect): Vect {
	return vmult(a, 1 / (vlength(a) + CPFLOAT_MIN));
}

/** Spherical linearly interpolate between v1 and v2. */
export function vslerp(v1: Vect, v2: Vect, t: number): Vect {
	const dot = vdot(vnormalize(v1), vnormalize(v2));
	const omega = Math.acos(fclamp(dot, -1, 1));

	if (omega < 1e-3) {
		// Lerp for tiny angles to avoid dividing by sin(omega) ~ 0.
		return vlerp(v1, v2, t);
	}
	const denom = 1 / Math.sin(omega);
	return vadd(vmult(v1, Math.sin((1 - t) * omega) * denom), vmult(v2, Math.sin(t * omega) * denom));
}

/** Spherical linearly interpolate between v1 towards v2 by no more than angle a radians. */
export function vslerpconst(v1: Vect, v2: Vect, a: number): Vect {
	const dot = vdot(vnormalize(v1), vnormalize(v2));
	const omega = Math.acos(fclamp(dot, -1, 1));
	return vslerp(v1, v2, fmin(a, omega) / omega);
}

/** Clamp a to length len. */
export function vclamp(a: Vect, len: number): Vect {
	return vdot(a, a) > len * len ? vmult(vnormalize(a), len) : a;
}

/** Linearly interpolate between v1 towards v2 by distance d. */
export function vlerpconst(v1: Vect, v2: Vect, d: number): Vect {
	return vadd(v1, vclamp(vsub(v2, v1), d));
}

export function vdist(v1: Vect, v2: Vect): number {
	return vlength(vsub(v1, v2));
}

export function vdistsq(v1: Vect, v2: Vect): number {
	return vlengthsq(vsub(v1, v2));
}

/** Returns true if the distance between v1 and v2 is less than dist. */
export function vnear(v1: Vect, v2: Vect, dist: number): boolean {
	return vdistsq(v1, v2) < dist * dist;
}

/** Row major 2x2 matrix [[a, b], [c, d]]. */
export interface Mat2x2 {
	readonly a: number;
	readonly b: number;
	readonly c: number;
	readonly d: number;
}

export function mat2x2New(a: number, b: number, c: number, d: number): Mat2x2 {
	return { a, b, c, d };
}

export function mat2x2Transform(m: Mat2x2, a: Vect): Vect {
	return v(a.x * m.a + a.y * m.b, a.x * m.c + a.y * m.d);
}

/** Returns the closest point on the line segment ab to the point p. */
export function closestPointOnSegment(p: Vect, a: Vect, b: Vect): Vect {
	const delta = vsub(a, b);
	const t = fclamp01(vdot(delta, vsub(p, b)) / vlengthsq(delta));
	return vadd(b, vmult(delta, t));
}
