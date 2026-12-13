// Solver math shared by the contact solver and the joints (chipmunk_private.h).
import type { Body } from './body.js';
import { assertSoft } from './types.js';
import { type Mat2x2, type Vect, mat2x2New, vadd, vcross, vdot, vmult, vneg, vperp, vsub } from './vect.js';

export function relativeVelocity(a: Body, b: Body, r1: Vect, r2: Vect): Vect {
	const v1Sum = vadd(a.v, vmult(vperp(r1), a.w));
	const v2Sum = vadd(b.v, vmult(vperp(r2), b.w));
	return vsub(v2Sum, v1Sum);
}

export function normalRelativeVelocity(a: Body, b: Body, r1: Vect, r2: Vect, n: Vect): number {
	return vdot(relativeVelocity(a, b, r1, r2), n);
}

export function applyImpulse(body: Body, j: Vect, r: Vect): void {
	body.v = vadd(body.v, vmult(j, body.mInv));
	body.w += body.iInv * vcross(r, j);
}

export function applyImpulses(a: Body, b: Body, r1: Vect, r2: Vect, j: Vect): void {
	applyImpulse(a, vneg(j), r1);
	applyImpulse(b, j, r2);
}

export function applyBiasImpulse(body: Body, j: Vect, r: Vect): void {
	body.vBias = vadd(body.vBias, vmult(j, body.mInv));
	body.wBias += body.iInv * vcross(r, j);
}

export function applyBiasImpulses(a: Body, b: Body, r1: Vect, r2: Vect, j: Vect): void {
	applyBiasImpulse(a, vneg(j), r1);
	applyBiasImpulse(b, j, r2);
}

function kScalarBody(body: Body, r: Vect, n: Vect): number {
	const rcn = vcross(r, n);
	return body.mInv + body.iInv * rcn * rcn;
}

/** Effective mass along n of the two bodies at offsets r1 and r2. */
export function kScalar(a: Body, b: Body, r1: Vect, r2: Vect, n: Vect): number {
	const value = kScalarBody(a, r1, n) + kScalarBody(b, r2, n);
	assertSoft(value !== 0, 'Unsolvable collision or constraint.');
	return value;
}

/** Inverse of the 2x2 effective mass matrix of the two bodies at offsets r1 and r2. */
export function kTensor(a: Body, b: Body, r1: Vect, r2: Vect): Mat2x2 {
	const mSum = a.mInv + b.mInv;

	// Start with Identity*mSum.
	let k11 = mSum;
	let k12 = 0;
	let k21 = 0;
	let k22 = mSum;

	const aIInv = a.iInv;
	const r1xsq = r1.x * r1.x * aIInv;
	const r1ysq = r1.y * r1.y * aIInv;
	const r1nxy = -r1.x * r1.y * aIInv;
	k11 += r1ysq; k12 += r1nxy;
	k21 += r1nxy; k22 += r1xsq;

	const bIInv = b.iInv;
	const r2xsq = r2.x * r2.x * bIInv;
	const r2ysq = r2.y * r2.y * bIInv;
	const r2nxy = -r2.x * r2.y * bIInv;
	k11 += r2ysq; k12 += r2nxy;
	k21 += r2nxy; k22 += r2xsq;

	const det = k11 * k22 - k12 * k21;
	assertSoft(det !== 0, 'Unsolvable constraint.');

	const detInv = 1 / det;
	return mat2x2New(
		k22 * detInv, -k12 * detInv,
		-k21 * detInv, k11 * detInv,
	);
}

/** Fraction of the error to correct per step for an error bias expressed per second. */
export function biasCoef(errorBias: number, dt: number): number {
	return 1 - Math.pow(errorBias, dt);
}
