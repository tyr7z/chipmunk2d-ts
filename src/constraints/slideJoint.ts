import type { Body } from '../body.js';
import { Constraint } from '../constraint.js';
import { applyImpulses, biasCoef, kScalar, relativeVelocity } from '../impulse.js';
import { transformVect } from '../transform.js';
import { fabs, fclamp } from '../types.js';
import { type Vect, vadd, vdot, veql, vlength, vmult, vneg, vnormalize, vsub, vzero } from '../vect.js';

/** Keeps the distance between the anchor points of two bodies within [min, max], like a chain. */
export class SlideJoint extends Constraint {
	anchorA: Vect;
	anchorB: Vect;
	min: number;
	max: number;

	r1: Vect = vzero;
	r2: Vect = vzero;
	n: Vect = vzero;
	nMass = 0;

	jnAcc = 0;
	bias = 0;

	/** anchorA and anchorB are body local; min and max are the allowed distances between them. */
	constructor(a: Body, b: Body, anchorA: Vect, anchorB: Vect, min: number, max: number) {
		super(a, b);

		this.anchorA = anchorA;
		this.anchorB = anchorB;
		this.min = min;
		this.max = max;
	}

	preStep(dt: number): void {
		const a = this.a;
		const b = this.b;

		this.r1 = transformVect(a.transform, vsub(this.anchorA, a.cog));
		this.r2 = transformVect(b.transform, vsub(this.anchorB, b.cog));

		const delta = vsub(vadd(b.p, this.r2), vadd(a.p, this.r1));
		const dist = vlength(delta);
		let pdist = 0;
		if (dist > this.max) {
			pdist = dist - this.max;
			this.n = vnormalize(delta);
		} else if (dist < this.min) {
			pdist = this.min - dist;
			this.n = vneg(vnormalize(delta));
		} else {
			this.n = vzero;
			this.jnAcc = 0;
		}

		this.nMass = 1 / kScalar(a, b, this.r1, this.r2, this.n);

		const maxBias = this.maxBias;
		this.bias = fclamp(-biasCoef(this.errorBias, dt) * pdist / dt, -maxBias, maxBias);
	}

	applyCachedImpulse(dtCoef: number): void {
		const j = vmult(this.n, this.jnAcc * dtCoef);
		applyImpulses(this.a, this.b, this.r1, this.r2, j);
	}

	applyImpulse(dt: number): void {
		if (veql(this.n, vzero)) return;

		const a = this.a;
		const b = this.b;

		const n = this.n;
		const r1 = this.r1;
		const r2 = this.r2;

		const vr = relativeVelocity(a, b, r1, r2);
		const vrn = vdot(vr, n);

		let jn = (this.bias - vrn) * this.nMass;
		const jnOld = this.jnAcc;
		this.jnAcc = fclamp(jnOld + jn, -this.maxForce * dt, 0);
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

	/** Minimum distance the joint will maintain between the two anchors. */
	getMin(): number {
		return this.min;
	}

	setMin(min: number): void {
		this.activateBodies();
		this.min = min;
	}

	/** Maximum distance the joint will maintain between the two anchors. */
	getMax(): number {
		return this.max;
	}

	setMax(max: number): void {
		this.activateBodies();
		this.max = max;
	}
}
