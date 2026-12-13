import type { Body } from '../body.js';
import { Constraint } from '../constraint.js';
import { applyImpulses, biasCoef, kScalar, normalRelativeVelocity } from '../impulse.js';
import { transformPoint, transformVect } from '../transform.js';
import { assertWarn, fabs, fclamp } from '../types.js';
import { type Vect, vadd, vlength, vmult, vsub, vzero } from '../vect.js';

/** Keeps the anchor points of two bodies at a fixed distance, like a massless rod. */
export class PinJoint extends Constraint {
	anchorA: Vect;
	anchorB: Vect;
	dist: number;

	r1: Vect = vzero;
	r2: Vect = vzero;
	n: Vect = vzero;
	nMass = 0;

	jnAcc = 0;
	bias = 0;

	/**
	 * anchorA and anchorB are body local. The distance between the anchors is measured when the
	 * joint is created; use setDist() to override it.
	 */
	constructor(a: Body, b: Body, anchorA: Vect, anchorB: Vect) {
		super(a, b);

		this.anchorA = anchorA;
		this.anchorB = anchorB;

		const p1 = transformPoint(a.transform, anchorA);
		const p2 = transformPoint(b.transform, anchorB);
		this.dist = vlength(vsub(p2, p1));

		assertWarn(this.dist > 0, 'You created a 0 length pin joint. A pivot joint will be much more stable.');
	}

	preStep(dt: number): void {
		const a = this.a;
		const b = this.b;

		this.r1 = transformVect(a.transform, vsub(this.anchorA, a.cog));
		this.r2 = transformVect(b.transform, vsub(this.anchorB, b.cog));

		const delta = vsub(vadd(b.p, this.r2), vadd(a.p, this.r1));
		const dist = vlength(delta);
		this.n = vmult(delta, 1 / (dist !== 0 ? dist : Infinity));

		this.nMass = 1 / kScalar(a, b, this.r1, this.r2, this.n);

		const maxBias = this.maxBias;
		this.bias = fclamp(-biasCoef(this.errorBias, dt) * (dist - this.dist) / dt, -maxBias, maxBias);
	}

	applyCachedImpulse(dtCoef: number): void {
		const j = vmult(this.n, this.jnAcc * dtCoef);
		applyImpulses(this.a, this.b, this.r1, this.r2, j);
	}

	applyImpulse(dt: number): void {
		const a = this.a;
		const b = this.b;
		const n = this.n;

		const vrn = normalRelativeVelocity(a, b, this.r1, this.r2, n);

		const jnMax = this.maxForce * dt;

		let jn = (this.bias - vrn) * this.nMass;
		const jnOld = this.jnAcc;
		this.jnAcc = fclamp(jnOld + jn, -jnMax, jnMax);
		jn = this.jnAcc - jnOld;

		applyImpulses(a, b, this.r1, this.r2, vmult(n, jn));
	}

	getImpulse(): number {
		return fabs(this.jnAcc);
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

	/** Distance the joint will maintain between the two anchors. */
	getDist(): number {
		return this.dist;
	}

	setDist(dist: number): void {
		this.activateBodies();
		this.dist = dist;
	}
}
