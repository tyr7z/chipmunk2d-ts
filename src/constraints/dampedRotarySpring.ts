import type { Body } from '../body.js';
import { Constraint } from '../constraint.js';
import { assertSoft } from '../types.js';

/** Spring torque callback: returns the torque for the current relative angle (a.a - b.a) of the bodies. */
export type DampedRotarySpringTorqueFunc = (spring: DampedRotarySpring, relativeAngle: number) => number;

const defaultSpringTorque: DampedRotarySpringTorqueFunc = (spring, relativeAngle) => (relativeAngle - spring.restAngle) * spring.stiffness;

/** Like a damped spring, but works on the relative angle of two bodies. */
export class DampedRotarySpring extends Constraint {
	restAngle: number;
	stiffness: number;
	damping: number;
	springTorqueFunc: DampedRotarySpringTorqueFunc = defaultSpringTorque;

	targetWrn = 0;
	wCoef = 0;

	iSum = 0;
	jAcc = 0;

	/**
	 * restAngle is the relative angle in radians the bodies want to have; stiffness and damping
	 * work like those of a damped spring.
	 */
	constructor(a: Body, b: Body, restAngle: number, stiffness: number, damping: number) {
		super(a, b);

		this.restAngle = restAngle;
		this.stiffness = stiffness;
		this.damping = damping;
	}

	preStep(dt: number): void {
		const a = this.a;
		const b = this.b;

		const moment = a.iInv + b.iInv;
		assertSoft(moment !== 0, 'Unsolvable spring.');
		this.iSum = 1 / moment;

		this.wCoef = 1 - Math.exp(-this.damping * dt * moment);
		this.targetWrn = 0;

		const jSpring = this.springTorqueFunc(this, a.a - b.a) * dt;
		this.jAcc = jSpring;

		a.w -= jSpring * a.iInv;
		b.w += jSpring * b.iInv;
	}

	applyCachedImpulse(_dtCoef: number): void {}

	applyImpulse(_dt: number): void {
		const a = this.a;
		const b = this.b;

		const wrn = a.w - b.w;

		// Angular velocity lost to drag.
		const wDamp = (this.targetWrn - wrn) * this.wCoef;
		this.targetWrn = wrn + wDamp;

		const jDamp = wDamp * this.iSum;
		this.jAcc += jDamp;

		a.w += jDamp * a.iInv;
		b.w -= jDamp * b.iInv;
	}

	/** Signed angular impulse applied by the spring in the last step. */
	getImpulse(): number {
		return this.jAcc;
	}

	/** Relative angle in radians that the bodies want to have. */
	getRestAngle(): number {
		return this.restAngle;
	}

	setRestAngle(restAngle: number): void {
		this.activateBodies();
		this.restAngle = restAngle;
	}

	/** Stiffness of the spring in torque/radian. */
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

	/** Callback that computes the spring torque. (defaults to (relativeAngle - restAngle) * stiffness) */
	getSpringTorqueFunc(): DampedRotarySpringTorqueFunc {
		return this.springTorqueFunc;
	}

	setSpringTorqueFunc(springTorqueFunc: DampedRotarySpringTorqueFunc): void {
		this.activateBodies();
		this.springTorqueFunc = springTorqueFunc;
	}
}
