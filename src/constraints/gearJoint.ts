import type { Body } from '../body.js';
import { Constraint } from '../constraint.js';
import { biasCoef } from '../impulse.js';
import { fabs, fclamp } from '../types.js';

/** Keeps the angular velocity ratio of two bodies constant. */
export class GearJoint extends Constraint {
	phase: number;
	ratio: number;
	ratioInv: number;

	iSum = 0;

	bias = 0;
	jAcc = 0;

	/**
	 * ratio is measured in absolute terms; it cannot be set relative to a third body's angular
	 * velocity. phase is the initial angular offset of the two bodies.
	 */
	constructor(a: Body, b: Body, phase: number, ratio: number) {
		super(a, b);

		this.phase = phase;
		this.ratio = ratio;
		this.ratioInv = 1 / ratio;
	}

	preStep(dt: number): void {
		const a = this.a;
		const b = this.b;

		this.iSum = 1 / (a.iInv * this.ratioInv + this.ratio * b.iInv);

		const maxBias = this.maxBias;
		this.bias = fclamp(-biasCoef(this.errorBias, dt) * (b.a * this.ratio - a.a - this.phase) / dt, -maxBias, maxBias);
	}

	applyCachedImpulse(dtCoef: number): void {
		const a = this.a;
		const b = this.b;

		const j = this.jAcc * dtCoef;
		a.w -= j * a.iInv * this.ratioInv;
		b.w += j * b.iInv;
	}

	applyImpulse(dt: number): void {
		const a = this.a;
		const b = this.b;

		const wr = b.w * this.ratio - a.w;

		const jMax = this.maxForce * dt;

		let j = (this.bias - wr) * this.iSum;
		const jOld = this.jAcc;
		this.jAcc = fclamp(jOld + j, -jMax, jMax);
		j = this.jAcc - jOld;

		a.w -= j * a.iInv * this.ratioInv;
		b.w += j * b.iInv;
	}

	getImpulse(): number {
		return fabs(this.jAcc);
	}

	/** Phase offset of the gears. */
	getPhase(): number {
		return this.phase;
	}

	setPhase(phase: number): void {
		this.activateBodies();
		this.phase = phase;
	}

	/** Ratio of the gears' angular velocities. */
	getRatio(): number {
		return this.ratio;
	}

	setRatio(ratio: number): void {
		this.activateBodies();
		this.ratio = ratio;
		this.ratioInv = 1 / ratio;
	}
}
