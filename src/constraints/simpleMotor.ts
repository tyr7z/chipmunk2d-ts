import type { Body } from '../body.js';
import { Constraint } from '../constraint.js';
import { fabs, fclamp } from '../types.js';

/**
 * Keeps the relative angular velocity of two bodies (a.w - b.w) at a constant rate. Set a
 * maximum force (torque), or the motor can apply a nearly infinite torque to keep the rate.
 */
export class SimpleMotor extends Constraint {
	rate: number;

	iSum = 0;

	jAcc = 0;

	/** rate is the desired relative angular velocity. */
	constructor(a: Body, b: Body, rate: number) {
		super(a, b);

		this.rate = rate;
	}

	preStep(_dt: number): void {
		this.iSum = 1 / (this.a.iInv + this.b.iInv);
	}

	applyCachedImpulse(dtCoef: number): void {
		const a = this.a;
		const b = this.b;

		const j = this.jAcc * dtCoef;
		a.w -= j * a.iInv;
		b.w += j * b.iInv;
	}

	applyImpulse(dt: number): void {
		const a = this.a;
		const b = this.b;

		const wr = b.w - a.w + this.rate;

		const jMax = this.maxForce * dt;

		let j = -wr * this.iSum;
		const jOld = this.jAcc;
		this.jAcc = fclamp(jOld + j, -jMax, jMax);
		j = this.jAcc - jOld;

		a.w -= j * a.iInv;
		b.w += j * b.iInv;
	}

	getImpulse(): number {
		return fabs(this.jAcc);
	}

	/** Rate of the motor. */
	getRate(): number {
		return this.rate;
	}

	setRate(rate: number): void {
		this.activateBodies();
		this.rate = rate;
	}
}
