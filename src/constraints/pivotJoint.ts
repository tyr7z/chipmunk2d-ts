import type { Body } from '../body.js';
import { Constraint } from '../constraint.js';
import { applyImpulses, biasCoef, kTensor, relativeVelocity } from '../impulse.js';
import { transformVect } from '../transform.js';
import { type Mat2x2, type Vect, mat2x2New, mat2x2Transform, vadd, vclamp, vlength, vmult, vsub, vzero } from '../vect.js';

/** Pins an anchor point on each of two bodies together, letting them rotate about it. */
export class PivotJoint extends Constraint {
	anchorA: Vect;
	anchorB: Vect;

	r1: Vect = vzero;
	r2: Vect = vzero;
	k: Mat2x2 = mat2x2New(0, 0, 0, 0);

	jAcc: Vect = vzero;
	bias: Vect = vzero;

	/**
	 * A pivot joint with body local anchors. Move the bodies into place first: the joint pulls
	 * the anchors together as soon as the space is simulated.
	 */
	constructor(a: Body, b: Body, anchorA: Vect, anchorB: Vect) {
		super(a, b);

		this.anchorA = anchorA;
		this.anchorB = anchorB;
	}

	/** A pivot joint around pivot, a point in world coordinates. The bodies must already be in place. */
	static fromPivot(a: Body, b: Body, pivot: Vect): PivotJoint {
		const anchorA = a.worldToLocal(pivot);
		const anchorB = b.worldToLocal(pivot);
		return new PivotJoint(a, b, anchorA, anchorB);
	}

	preStep(dt: number): void {
		const a = this.a;
		const b = this.b;

		this.r1 = transformVect(a.transform, vsub(this.anchorA, a.cog));
		this.r2 = transformVect(b.transform, vsub(this.anchorB, b.cog));

		this.k = kTensor(a, b, this.r1, this.r2);

		const delta = vsub(vadd(b.p, this.r2), vadd(a.p, this.r1));
		this.bias = vclamp(vmult(delta, -biasCoef(this.errorBias, dt) / dt), this.maxBias);
	}

	applyCachedImpulse(dtCoef: number): void {
		applyImpulses(this.a, this.b, this.r1, this.r2, vmult(this.jAcc, dtCoef));
	}

	applyImpulse(dt: number): void {
		const a = this.a;
		const b = this.b;

		const r1 = this.r1;
		const r2 = this.r2;

		const vr = relativeVelocity(a, b, r1, r2);

		let j = mat2x2Transform(this.k, vsub(this.bias, vr));
		const jOld = this.jAcc;
		this.jAcc = vclamp(vadd(this.jAcc, j), this.maxForce * dt);
		j = vsub(this.jAcc, jOld);

		applyImpulses(a, b, this.r1, this.r2, j);
	}

	getImpulse(): number {
		return vlength(this.jAcc);
	}

	/** Location of the first anchor relative to the first body. */
	getAnchorA(): Vect {
		return this.anchorA;
	}

	setAnchorA(anchorA: Vect): void {
		this.activateBodies();
		this.anchorA = anchorA;
	}

	/** Location of the second anchor relative to the second body. */
	getAnchorB(): Vect {
		return this.anchorB;
	}

	setAnchorB(anchorB: Vect): void {
		this.activateBodies();
		this.anchorB = anchorB;
	}
}
