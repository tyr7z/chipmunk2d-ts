import type { Body } from '../body.js';
import { Constraint } from '../constraint.js';
import { biasCoef } from '../impulse.js';
import { fabs, fclamp } from '../types.js';

/**
 * Keeps the relative angle of two bodies (b.a - a.a) within [min, max] radians. The range may
 * span more than a full revolution.
 */
export class RotaryLimitJoint extends Constraint {
	min: number;
	max: number;

	iSum = 0;

	bias = 0;
	jAcc = 0;

	/** min and max are the angular limits in radians. */
	constructor(a: Body, b: Body, min: number, max: number) {
		super(a, b);

		this.min = min;
		this.max = max;
	}

	preStep(dt: number): void {
		const a = this.a;
		const b = this.b;

		const dist = b.a - a.a;
		let pdist = 0;
		if (dist > this.max) {
			pdist = this.max - dist;
		} else if (dist < this.min) {
			pdist = this.min - dist;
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

		const jMax = this.maxForce * dt;

		let j = -(this.bias + wr) * this.iSum;
		const jOld = this.jAcc;
		if (this.bias < 0) {
			this.jAcc = fclamp(jOld + j, 0, jMax);
		} else {
			this.jAcc = fclamp(jOld + j, -jMax, 0);
		}
		j = this.jAcc - jOld;

		a.w -= j * a.iInv;
		b.w += j * b.iInv;
	}

	getImpulse(): number {
		return fabs(this.jAcc);
	}

	/** Minimum relative angle in radians. */
	getMin(): number {
		return this.min;
	}

	setMin(min: number): void {
		this.activateBodies();
		this.min = min;
	}

	/** Maximum relative angle in radians. */
	getMax(): number {
		return this.max;
	}

	setMax(max: number): void {
		this.activateBodies();
		this.max = max;
	}
}
