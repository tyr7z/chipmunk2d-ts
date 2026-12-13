import type { Body } from './body.js';
import type { Space } from './space.js';
import { DEFAULT_ERROR_BIAS, assertHard } from './types.js';

/** Callback called before solving a joint. */
export type ConstraintPreSolveFunc = (constraint: Constraint, space: Space) => void;
/** Callback called after solving a joint. */
export type ConstraintPostSolveFunc = (constraint: Constraint, space: Space) => void;

/**
 * Base class of the joints. Subclasses implement the solver steps.
 *
 * The fields mirror cpConstraint and are private API: read and write them through the accessors.
 */
export abstract class Constraint {
	space: Space | null = null;

	/** Links in the constraint lists of bodies a and b. */
	nextA: Constraint | null = null;
	nextB: Constraint | null = null;

	maxForce = Infinity;
	errorBias = DEFAULT_ERROR_BIAS;
	maxBias = Infinity;

	collideBodies = true;

	preSolve: ConstraintPreSolveFunc | null = null;
	postSolve: ConstraintPostSolveFunc | null = null;

	userData: unknown = null;

	constructor(public a: Body, public b: Body) {}

	abstract preStep(dt: number): void;
	abstract applyCachedImpulse(dtCoef: number): void;
	abstract applyImpulse(dt: number): void;
	/** The most recent impulse applied by this constraint. */
	abstract getImpulse(): number;

	activateBodies(): void {
		this.a.activate();
		this.b.activate();
	}

	getSpace(): Space | null {
		return this.space;
	}

	getBodyA(): Body {
		return this.a;
	}

	getBodyB(): Body {
		return this.b;
	}

	/** Maximum force the constraint is allowed to use. (defaults to Infinity) */
	getMaxForce(): number {
		return this.maxForce;
	}

	setMaxForce(maxForce: number): void {
		assertHard(maxForce >= 0, 'maxForce must be positive.');
		this.activateBodies();
		this.maxForce = maxForce;
	}

	/**
	 * Rate at which joint error is corrected, expressed as the fraction of error remaining
	 * after one second. Defaults to pow(1.0 - 0.1, 60.0): 10% of the error is corrected every
	 * 1/60th of a second.
	 */
	getErrorBias(): number {
		return this.errorBias;
	}

	setErrorBias(errorBias: number): void {
		assertHard(errorBias >= 0, 'errorBias must be positive.');
		this.activateBodies();
		this.errorBias = errorBias;
	}

	/** Maximum rate at which joint error is corrected. (defaults to Infinity) */
	getMaxBias(): number {
		return this.maxBias;
	}

	setMaxBias(maxBias: number): void {
		assertHard(maxBias >= 0, 'maxBias must be positive.');
		this.activateBodies();
		this.maxBias = maxBias;
	}

	/** Whether the two bodies connected by the constraint are allowed to collide. (defaults to true) */
	getCollideBodies(): boolean {
		return this.collideBodies;
	}

	setCollideBodies(collideBodies: boolean): void {
		this.activateBodies();
		this.collideBodies = collideBodies;
	}

	getPreSolveFunc(): ConstraintPreSolveFunc | null {
		return this.preSolve;
	}

	setPreSolveFunc(preSolveFunc: ConstraintPreSolveFunc | null): void {
		this.preSolve = preSolveFunc;
	}

	getPostSolveFunc(): ConstraintPostSolveFunc | null {
		return this.postSolve;
	}

	setPostSolveFunc(postSolveFunc: ConstraintPostSolveFunc | null): void {
		this.postSolve = postSolveFunc;
	}

	getUserData(): unknown {
		return this.userData;
	}

	setUserData(userData: unknown): void {
		this.userData = userData;
	}
}
