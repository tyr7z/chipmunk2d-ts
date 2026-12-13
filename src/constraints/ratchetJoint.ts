import type { Body } from '../body.js';
import { Constraint } from '../constraint.js';
import { biasCoef } from '../impulse.js';
import { fabs, fclamp } from '../types.js';

/**
 * Works like a socket wrench: the relative angle of the bodies (b.a - a.a) moves freely in the
 * direction of ratchet's sign, and stops at the last tooth when turned back.
 */
export class RatchetJoint extends Constraint {
	angle: number;
	phase: number;
	ratchet: number;

	iSum = 0;

	bias = 0;
	jAcc = 0;

	/** ratchet is the angular distance between clicks; phase is the offset used to place the teeth. */
	constructor(a: Body, b: Body, phase: number, ratchet: number) {
		super(a, b);

		this.phase = phase;
		this.ratchet = ratchet;

		this.angle = b.a - a.a;
	}

	preStep(dt: number): void {
		const a = this.a;
		const b = this.b;

		const angle = this.angle;
		const phase = this.phase;
		const ratchet = this.ratchet;

		const delta = b.a - a.a;
		const diff = angle - delta;
		let pdist = 0;

		if (diff * ratchet > 0) {
			pdist = diff;
		} else {
			this.angle = Math.floor((delta - phase) / ratchet) * ratchet + phase;
		}

		this.iSum = 1 / (a.iInv + b.iInv);

		const maxBias = this.maxBias;
		this.bias = fclamp(-biasCoef(this.errorBias, dt) * pdist / dt, -maxBias, maxBias);

		// A zero bias means the joint is not at a limit.
		if (this.bias === 0) this.jAcc = 0;
	}

	applyCachedImpulse(dtCoef: number): void {
		const a = this.a;
		const b = this.b;

		const j = this.jAcc * dtCoef;
		a.w -= j * a.iInv;
		b.w += j * b.iInv;
	}

	applyImpulse(dt: number): void {
		if (this.bias === 0) return;

		const a = this.a;
		const b = this.b;

		const wr = b.w - a.w;
		const ratchet = this.ratchet;

		const jMax = this.maxForce * dt;

		let j = -(this.bias + wr) * this.iSum;
		const jOld = this.jAcc;
		this.jAcc = fclamp((jOld + j) * ratchet, 0, jMax * fabs(ratchet)) / ratchet;
		j = this.jAcc - jOld;

		a.w -= j * a.iInv;
		b.w += j * b.iInv;
	}

	getImpulse(): number {
		return fabs(this.jAcc);
	}

	/** Angle of the current ratchet tooth. */
	getAngle(): number {
		return this.angle;
	}

	setAngle(angle: number): void {
		this.activateBodies();
		this.angle = angle;
	}

	/** Phase offset of the ratchet. */
	getPhase(): number {
		return this.phase;
	}

	setPhase(phase: number): void {
		this.activateBodies();
		this.phase = phase;
	}

	/** Angular distance of each ratchet. */
	getRatchet(): number {
		return this.ratchet;
	}

	setRatchet(ratchet: number): void {
		this.activateBodies();
		this.ratchet = ratchet;
	}
}
