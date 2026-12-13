import type { Body } from '../body.js';
import { Constraint } from '../constraint.js';
import { applyImpulses, kScalar, normalRelativeVelocity } from '../impulse.js';
import { transformVect } from '../transform.js';
import { assertSoft } from '../types.js';
import { type Vect, vadd, vlength, vmult, vsub, vzero } from '../vect.js';

/** Spring force callback: returns the force along the spring for the current distance between the anchors. */
export type DampedSpringForceFunc = (spring: DampedSpring, dist: number) => number;

const defaultSpringForce: DampedSpringForceFunc = (spring, dist) => (spring.restLength - dist) * spring.stiffness;

/** A damped spring between an anchor point on each of two bodies. */
export class DampedSpring extends Constraint {
	anchorA: Vect;
	anchorB: Vect;
	restLength: number;
	stiffness: number;
	damping: number;
	springForceFunc: DampedSpringForceFunc = defaultSpringForce;

	targetVrn = 0;
	vCoef = 0;

	r1: Vect = vzero;
	r2: Vect = vzero;
	nMass = 0;
	n: Vect = vzero;

	jAcc = 0;

	/**
	 * anchorA and anchorB are body local. restLength is the distance the spring wants to be,
	 * stiffness is the spring constant in force/distance, and damping is how soft to make the
	 * damping of the spring.
	 */
	constructor(a: Body, b: Body, anchorA: Vect, anchorB: Vect, restLength: number, stiffness: number, damping: number) {
		super(a, b);

		this.anchorA = anchorA;
		this.anchorB = anchorB;

		this.restLength = restLength;
		this.stiffness = stiffness;
		this.damping = damping;
	}

	preStep(dt: number): void {
		const a = this.a;
		const b = this.b;

		this.r1 = transformVect(a.transform, vsub(this.anchorA, a.cog));
		this.r2 = transformVect(b.transform, vsub(this.anchorB, b.cog));

		const delta = vsub(vadd(b.p, this.r2), vadd(a.p, this.r1));
		const dist = vlength(delta);
		this.n = vmult(delta, 1 / (dist !== 0 ? dist : Infinity));

		const k = kScalar(a, b, this.r1, this.r2, this.n);
		assertSoft(k !== 0, 'Unsolvable spring.');
		this.nMass = 1 / k;

		this.targetVrn = 0;
		this.vCoef = 1 - Math.exp(-this.damping * dt * k);

		const fSpring = this.springForceFunc(this, dist);
		const jSpring = this.jAcc = fSpring * dt;
		applyImpulses(a, b, this.r1, this.r2, vmult(this.n, jSpring));
	}

	applyCachedImpulse(_dtCoef: number): void {}

	applyImpulse(_dt: number): void {
		const a = this.a;
		const b = this.b;

		const n = this.n;
		const r1 = this.r1;
		const r2 = this.r2;

		const vrn = normalRelativeVelocity(a, b, r1, r2, n);

		// Velocity lost to drag.
		const vDamp = (this.targetVrn - vrn) * this.vCoef;
		this.targetVrn = vrn + vDamp;

		const jDamp = vDamp * this.nMass;
		this.jAcc += jDamp;
		applyImpulses(a, b, this.r1, this.r2, vmult(this.n, jDamp));
	}

	/** Signed impulse applied along the spring in the last step. */
	getImpulse(): number {
		return this.jAcc;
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

	/** Rest length of the spring. */
	getRestLength(): number {
		return this.restLength;
	}

	setRestLength(restLength: number): void {
		this.activateBodies();
		this.restLength = restLength;
	}

	/** Stiffness of the spring in force/distance. */
	getStiffness(): number {
		return this.stiffness;
	}

	setStiffness(stiffness: number): void {
		this.activateBodies();
		this.stiffness = stiffness;
	}

	/** Damping of the spring. */
	getDamping(): number {
		return this.damping;
	}

	setDamping(damping: number): void {
		this.activateBodies();
		this.damping = damping;
	}

	/** Callback that computes the spring force. (defaults to a linear spring: (restLength - dist) * stiffness) */
	getSpringForceFunc(): DampedSpringForceFunc {
		return this.springForceFunc;
	}

	setSpringForceFunc(springForceFunc: DampedSpringForceFunc): void {
		this.activateBodies();
		this.springForceFunc = springForceFunc;
	}
}
