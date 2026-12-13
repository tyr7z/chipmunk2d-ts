// Shared-memory form of the impulse solver, for HastySpace. The main thread copies a step's solver
// state into SharedArrayBuffers, then it and the worker threads run solvePacked() on the same
// memory at once, racing on body velocities and accumulated impulses like cpHastySpace's pthreads.
// Each solve function repeats the arithmetic of the matching applyImpulse() operation for
// operation, so a single thread gets bit-identical results.
import type { Arbiter } from './arbiter.js';
import type { Body } from './body.js';
import { MAX_CONTACTS_PER_ARBITER } from './collision.js';
import type { Constraint } from './constraint.js';
import { DampedRotarySpring } from './constraints/dampedRotarySpring.js';
import { DampedSpring } from './constraints/dampedSpring.js';
import { GearJoint } from './constraints/gearJoint.js';
import { GrooveJoint } from './constraints/grooveJoint.js';
import { PinJoint } from './constraints/pinJoint.js';
import { PivotJoint } from './constraints/pivotJoint.js';
import { RatchetJoint } from './constraints/ratchetJoint.js';
import { RotaryLimitJoint } from './constraints/rotaryLimitJoint.js';
import { SimpleMotor } from './constraints/simpleMotor.js';
import { SlideJoint } from './constraints/slideJoint.js';
import { CPFLOAT_MIN, fabs, fclamp, fmax } from './types.js';
import { type Vect, v } from './vect.js';

// Int32 slots of the control block shared by the main thread and one solver thread.
/** Bumped by the main thread for each command. */
export const CONTROL_SEQ = 0;
export const CONTROL_COMMAND = 1;
/** The last seq the thread finished. */
export const CONTROL_DONE = 2;
export const CONTROL_READY = 3;
export const CONTROL_FAILED = 4;
export const CONTROL_LENGTH = 5;

export const COMMAND_SOLVE = 0;
export const COMMAND_EXIT = 1;

/** The message that starts a solver thread. */
export interface SolverThreadInit {
	control: SharedArrayBuffer;
	ints: SharedArrayBuffer;
	floats: SharedArrayBuffer;
}

const INITIAL_BYTES = 1 << 16;
const MAX_INT_BYTES = 1 << 25;
const MAX_FLOAT_BYTES = 1 << 27;

/** Whether the host has the growable SharedArrayBuffers that SolverBuffers needs. */
export function hasGrowableSharedMemory(): boolean {
	return typeof SharedArrayBuffer === 'function' && new SharedArrayBuffer(0, { maxByteLength: 1 }).growable === true;
}

// The int buffer holds a header, then one record per arbiter and per constraint:
// [bodyA, bodyB, contact count] for arbiters and [kind, bodyA, bodyB] for constraints. Bodies are
// given as offsets into the float buffer.
const HEADER_ARBITERS = 0;
const HEADER_CONSTRAINTS = 1;
const HEADER_ITERATIONS = 2;
const HEADER_ARBITER_BASE = 3;
const HEADER_CONSTRAINT_BASE = 4;
const INT_HEADER = 5;
const RECORD_INTS = 3;

// The float buffer holds dt, then the bodies, the arbiters and the constraints, each with a fixed
// size.
const HEADER_DT = 0;
const FLOAT_HEADER = 1;

const BODY_VX = 0;
const BODY_VY = 1;
const BODY_W = 2;
const BODY_VBX = 3;
const BODY_VBY = 4;
const BODY_WB = 5;
const BODY_M_INV = 6;
const BODY_I_INV = 7;
const BODY_SIZE = 8;

const ARB_N_X = 0;
const ARB_N_Y = 1;
const ARB_SURFACE_VX = 2;
const ARB_SURFACE_VY = 3;
const ARB_FRICTION = 4;
const ARB_HEADER = 5;

const CON_R1_X = 0;
const CON_R1_Y = 1;
const CON_R2_X = 2;
const CON_R2_Y = 3;
const CON_N_MASS = 4;
const CON_T_MASS = 5;
const CON_BOUNCE = 6;
const CON_BIAS = 7;
const CON_JN_ACC = 8;
const CON_JT_ACC = 9;
const CON_J_BIAS = 10;
const CONTACT_SIZE = 11;

const ARBITER_SIZE = ARB_HEADER + MAX_CONTACTS_PER_ARBITER * CONTACT_SIZE;

enum SolverKind {
	PinJoint,
	SlideJoint,
	PivotJoint,
	GrooveJoint,
	DampedSpring,
	DampedRotarySpring,
	RotaryLimitJoint,
	RatchetJoint,
	GearJoint,
	SimpleMotor,
}

// Joints between anchor points start with the anchor offsets.
const R1_X = 0;
const R1_Y = 1;
const R2_X = 2;
const R2_Y = 3;

// PinJoint and SlideJoint.
const PIN_N_X = 4;
const PIN_N_Y = 5;
const PIN_N_MASS = 6;
const PIN_BIAS = 7;
const PIN_JN_ACC = 8;
const PIN_MAX_FORCE = 9;

// PivotJoint and GrooveJoint.
const PIVOT_K_A = 4;
const PIVOT_K_B = 5;
const PIVOT_K_C = 6;
const PIVOT_K_D = 7;
const PIVOT_BIAS_X = 8;
const PIVOT_BIAS_Y = 9;
const PIVOT_J_ACC_X = 10;
const PIVOT_J_ACC_Y = 11;
const PIVOT_MAX_FORCE = 12;
const GROOVE_TN_X = 13;
const GROOVE_TN_Y = 14;
const GROOVE_CLAMP = 15;

const SPRING_N_X = 4;
const SPRING_N_Y = 5;
const SPRING_N_MASS = 6;
const SPRING_TARGET_VRN = 7;
const SPRING_V_COEF = 8;
const SPRING_J_ACC = 9;

// Rotational joints.
const I_SUM = 0;
const J_ACC = 1;
const MAX_FORCE = 2;
const ROTARY_SPRING_TARGET_WRN = 2;
const ROTARY_SPRING_W_COEF = 3;
// RotaryLimitJoint, RatchetJoint and GearJoint.
const ROTARY_BIAS = 3;
const RATCHET = 4;
const GEAR_RATIO = 4;
const GEAR_RATIO_INV = 5;
const MOTOR_RATE = 3;

const CONSTRAINT_SIZE = 16;

// Fixed-length views of a whole buffer, to replace when it grows. V8 runs the solver about ten
// times slower on views that track the length of a growable buffer.
export function int32View(buffer: SharedArrayBuffer): Int32Array {
	return new Int32Array(buffer, 0, buffer.byteLength / Int32Array.BYTES_PER_ELEMENT);
}

export function float64View(buffer: SharedArrayBuffer): Float64Array {
	return new Float64Array(buffer, 0, buffer.byteLength / Float64Array.BYTES_PER_ELEMENT);
}

/** Grows buffer to hold at least byteLength bytes. Returns false if that is past its maximum. */
function reserve(buffer: SharedArrayBuffer, byteLength: number): boolean {
	if (byteLength <= buffer.byteLength) return true;
	if (byteLength > buffer.maxByteLength) return false;

	buffer.grow(Math.min(Math.max(byteLength, 2 * buffer.byteLength), buffer.maxByteLength));
	return true;
}

/** The SharedArrayBuffers that hold one step's solver state, and the copying in and out of them. */
export class SolverBuffers {
	readonly ints = new SharedArrayBuffer(INITIAL_BYTES, { maxByteLength: MAX_INT_BYTES });
	readonly floats = new SharedArrayBuffer(INITIAL_BYTES, { maxByteLength: MAX_FLOAT_BYTES });

	intView = int32View(this.ints);
	floatView = float64View(this.floats);

	/** The bodies of the packed records, in the order of their slots in the float buffer. */
	private readonly bodies: Body[] = [];
	private readonly bodyOffsets = new Map<Body, number>();

	/**
	 * Copies the solver state of a step's arbiters and constraints into the buffers, to be solved
	 * with the given number of iterations. Returns false if a constraint's applyImpulse() is not one
	 * of the built-in joints' or the state is too large for the buffers.
	 */
	pack(arbiters: readonly Arbiter[], constraints: readonly Constraint[], dt: number, iterations: number): boolean {
		const arbiterCount = arbiters.length;
		const constraintCount = constraints.length;
		const recordCount = arbiterCount + constraintCount;

		// Each record names two bodies at most.
		const arbiterBase = FLOAT_HEADER + 2 * recordCount * BODY_SIZE;
		const constraintBase = arbiterBase + arbiterCount * ARBITER_SIZE;
		const floatCount = constraintBase + constraintCount * CONSTRAINT_SIZE;
		const intCount = INT_HEADER + recordCount * RECORD_INTS;
		if (!reserve(this.floats, floatCount * Float64Array.BYTES_PER_ELEMENT)) return false;
		if (!reserve(this.ints, intCount * Int32Array.BYTES_PER_ELEMENT)) return false;
		if (this.intView.byteLength !== this.ints.byteLength) this.intView = int32View(this.ints);
		if (this.floatView.byteLength !== this.floats.byteLength) this.floatView = float64View(this.floats);

		const ints = this.intView;
		const floats = this.floatView;
		this.bodies.length = 0;
		this.bodyOffsets.clear();

		ints[HEADER_ARBITERS] = arbiterCount;
		ints[HEADER_CONSTRAINTS] = constraintCount;
		ints[HEADER_ITERATIONS] = iterations;
		ints[HEADER_ARBITER_BASE] = arbiterBase;
		ints[HEADER_CONSTRAINT_BASE] = constraintBase;
		floats[HEADER_DT] = dt;

		for (let i = 0; i < arbiterCount; i++) {
			const arb = arbiters[i];
			const contacts = arb.contacts;

			const r = INT_HEADER + i * RECORD_INTS;
			ints[r] = this.packBody(arb.bodyA);
			ints[r + 1] = this.packBody(arb.bodyB);
			ints[r + 2] = contacts.length;

			const o = arbiterBase + i * ARBITER_SIZE;
			floats[o + ARB_N_X] = arb.n.x;
			floats[o + ARB_N_Y] = arb.n.y;
			floats[o + ARB_SURFACE_VX] = arb.surfaceVr.x;
			floats[o + ARB_SURFACE_VY] = arb.surfaceVr.y;
			floats[o + ARB_FRICTION] = arb.u;

			for (let k = 0; k < contacts.length; k++) {
				const con = contacts[k];
				const c = o + ARB_HEADER + k * CONTACT_SIZE;
				floats[c + CON_R1_X] = con.r1.x;
				floats[c + CON_R1_Y] = con.r1.y;
				floats[c + CON_R2_X] = con.r2.x;
				floats[c + CON_R2_Y] = con.r2.y;
				floats[c + CON_N_MASS] = con.nMass;
				floats[c + CON_T_MASS] = con.tMass;
				floats[c + CON_BOUNCE] = con.bounce;
				floats[c + CON_BIAS] = con.bias;
				floats[c + CON_JN_ACC] = con.jnAcc;
				floats[c + CON_JT_ACC] = con.jtAcc;
				floats[c + CON_J_BIAS] = con.jBias;
			}
		}

		for (let i = 0; i < constraintCount; i++) {
			const constraint = constraints[i];
			const kind = packConstraint(floats, constraintBase + i * CONSTRAINT_SIZE, constraint);
			if (kind === null) return false;

			const r = INT_HEADER + (arbiterCount + i) * RECORD_INTS;
			ints[r] = kind;
			ints[r + 1] = this.packBody(constraint.a);
			ints[r + 2] = this.packBody(constraint.b);
		}

		return true;
	}

	/** Copies the solved velocities and accumulated impulses back to the objects pack() read. */
	unpack(arbiters: readonly Arbiter[], constraints: readonly Constraint[]): void {
		const ints = this.intView;
		const floats = this.floatView;

		const bodies = this.bodies;
		for (let i = 0; i < bodies.length; i++) {
			const body = bodies[i];
			const o = FLOAT_HEADER + i * BODY_SIZE;
			body.v = v(floats[o + BODY_VX], floats[o + BODY_VY]);
			body.w = floats[o + BODY_W];
			body.vBias = v(floats[o + BODY_VBX], floats[o + BODY_VBY]);
			body.wBias = floats[o + BODY_WB];
		}
		bodies.length = 0;
		this.bodyOffsets.clear();

		const arbiterBase = ints[HEADER_ARBITER_BASE];
		for (let i = 0; i < arbiters.length; i++) {
			const contacts = arbiters[i].contacts;
			const o = arbiterBase + i * ARBITER_SIZE;
			for (let k = 0; k < contacts.length; k++) {
				const con = contacts[k];
				const c = o + ARB_HEADER + k * CONTACT_SIZE;
				con.jnAcc = floats[c + CON_JN_ACC];
				con.jtAcc = floats[c + CON_JT_ACC];
				con.jBias = floats[c + CON_J_BIAS];
			}
		}

		const constraintBase = ints[HEADER_CONSTRAINT_BASE];
		for (let i = 0; i < constraints.length; i++) {
			unpackConstraint(floats, constraintBase + i * CONSTRAINT_SIZE, constraints[i]);
		}
	}

	private packBody(body: Body): number {
		const known = this.bodyOffsets.get(body);
		if (known !== undefined) return known;

		const o = FLOAT_HEADER + this.bodies.length * BODY_SIZE;
		this.bodies.push(body);
		this.bodyOffsets.set(body, o);

		const floats = this.floatView;
		floats[o + BODY_VX] = body.v.x;
		floats[o + BODY_VY] = body.v.y;
		floats[o + BODY_W] = body.w;
		floats[o + BODY_VBX] = body.vBias.x;
		floats[o + BODY_VBY] = body.vBias.y;
		floats[o + BODY_WB] = body.wBias;
		floats[o + BODY_M_INV] = body.mInv;
		floats[o + BODY_I_INV] = body.iInv;
		return o;
	}
}

function packAnchors(f: Float64Array, o: number, r1: Vect, r2: Vect): void {
	f[o + R1_X] = r1.x;
	f[o + R1_Y] = r1.y;
	f[o + R2_X] = r2.x;
	f[o + R2_Y] = r2.y;
}

function packPinLayout(f: Float64Array, o: number, joint: PinJoint | SlideJoint): void {
	packAnchors(f, o, joint.r1, joint.r2);
	f[o + PIN_N_X] = joint.n.x;
	f[o + PIN_N_Y] = joint.n.y;
	f[o + PIN_N_MASS] = joint.nMass;
	f[o + PIN_BIAS] = joint.bias;
	f[o + PIN_JN_ACC] = joint.jnAcc;
	f[o + PIN_MAX_FORCE] = joint.maxForce;
}

function packPivotLayout(f: Float64Array, o: number, joint: PivotJoint | GrooveJoint): void {
	packAnchors(f, o, joint.r1, joint.r2);
	f[o + PIVOT_K_A] = joint.k.a;
	f[o + PIVOT_K_B] = joint.k.b;
	f[o + PIVOT_K_C] = joint.k.c;
	f[o + PIVOT_K_D] = joint.k.d;
	f[o + PIVOT_BIAS_X] = joint.bias.x;
	f[o + PIVOT_BIAS_Y] = joint.bias.y;
	f[o + PIVOT_J_ACC_X] = joint.jAcc.x;
	f[o + PIVOT_J_ACC_Y] = joint.jAcc.y;
	f[o + PIVOT_MAX_FORCE] = joint.maxForce;
}

function packRotaryLayout(f: Float64Array, o: number, joint: RotaryLimitJoint | RatchetJoint | GearJoint): void {
	f[o + I_SUM] = joint.iSum;
	f[o + J_ACC] = joint.jAcc;
	f[o + MAX_FORCE] = joint.maxForce;
	f[o + ROTARY_BIAS] = joint.bias;
}

// A subclass that overrides applyImpulse() can't be packed: solvePacked() only has the built-in
// joints' solvers.
function packConstraint(f: Float64Array, o: number, c: Constraint): SolverKind | null {
	if (c instanceof PinJoint && c.applyImpulse === PinJoint.prototype.applyImpulse) {
		packPinLayout(f, o, c);
		return SolverKind.PinJoint;
	}
	if (c instanceof SlideJoint && c.applyImpulse === SlideJoint.prototype.applyImpulse) {
		packPinLayout(f, o, c);
		return SolverKind.SlideJoint;
	}
	if (c instanceof PivotJoint && c.applyImpulse === PivotJoint.prototype.applyImpulse) {
		packPivotLayout(f, o, c);
		return SolverKind.PivotJoint;
	}
	if (c instanceof GrooveJoint && c.applyImpulse === GrooveJoint.prototype.applyImpulse) {
		packPivotLayout(f, o, c);
		f[o + GROOVE_TN_X] = c.grvTn.x;
		f[o + GROOVE_TN_Y] = c.grvTn.y;
		f[o + GROOVE_CLAMP] = c.clamp;
		return SolverKind.GrooveJoint;
	}
	if (c instanceof DampedSpring && c.applyImpulse === DampedSpring.prototype.applyImpulse) {
		packAnchors(f, o, c.r1, c.r2);
		f[o + SPRING_N_X] = c.n.x;
		f[o + SPRING_N_Y] = c.n.y;
		f[o + SPRING_N_MASS] = c.nMass;
		f[o + SPRING_TARGET_VRN] = c.targetVrn;
		f[o + SPRING_V_COEF] = c.vCoef;
		f[o + SPRING_J_ACC] = c.jAcc;
		return SolverKind.DampedSpring;
	}
	if (c instanceof DampedRotarySpring && c.applyImpulse === DampedRotarySpring.prototype.applyImpulse) {
		f[o + I_SUM] = c.iSum;
		f[o + J_ACC] = c.jAcc;
		f[o + ROTARY_SPRING_TARGET_WRN] = c.targetWrn;
		f[o + ROTARY_SPRING_W_COEF] = c.wCoef;
		return SolverKind.DampedRotarySpring;
	}
	if (c instanceof RotaryLimitJoint && c.applyImpulse === RotaryLimitJoint.prototype.applyImpulse) {
		packRotaryLayout(f, o, c);
		return SolverKind.RotaryLimitJoint;
	}
	if (c instanceof RatchetJoint && c.applyImpulse === RatchetJoint.prototype.applyImpulse) {
		packRotaryLayout(f, o, c);
		f[o + RATCHET] = c.ratchet;
		return SolverKind.RatchetJoint;
	}
	if (c instanceof GearJoint && c.applyImpulse === GearJoint.prototype.applyImpulse) {
		packRotaryLayout(f, o, c);
		f[o + GEAR_RATIO] = c.ratio;
		f[o + GEAR_RATIO_INV] = c.ratioInv;
		return SolverKind.GearJoint;
	}
	if (c instanceof SimpleMotor && c.applyImpulse === SimpleMotor.prototype.applyImpulse) {
		f[o + I_SUM] = c.iSum;
		f[o + J_ACC] = c.jAcc;
		f[o + MAX_FORCE] = c.maxForce;
		f[o + MOTOR_RATE] = c.rate;
		return SolverKind.SimpleMotor;
	}
	return null;
}

function unpackConstraint(f: Float64Array, o: number, c: Constraint): void {
	if (c instanceof PinJoint || c instanceof SlideJoint) {
		c.jnAcc = f[o + PIN_JN_ACC];
	} else if (c instanceof PivotJoint || c instanceof GrooveJoint) {
		c.jAcc = v(f[o + PIVOT_J_ACC_X], f[o + PIVOT_J_ACC_Y]);
	} else if (c instanceof DampedSpring) {
		c.targetVrn = f[o + SPRING_TARGET_VRN];
		c.jAcc = f[o + SPRING_J_ACC];
	} else if (c instanceof DampedRotarySpring) {
		c.targetWrn = f[o + ROTARY_SPRING_TARGET_WRN];
		c.jAcc = f[o + J_ACC];
	} else if (c instanceof RotaryLimitJoint || c instanceof RatchetJoint || c instanceof GearJoint || c instanceof SimpleMotor) {
		c.jAcc = f[o + J_ACC];
	}
}

/**
 * Runs the impulse solver over the state in the buffers: the header's number of iterations, each
 * a pass over the arbiters and then the constraints.
 */
export function solvePacked(ints: Int32Array, f: Float64Array): void {
	const arbiterCount = ints[HEADER_ARBITERS];
	const constraintCount = ints[HEADER_CONSTRAINTS];
	const iterations = ints[HEADER_ITERATIONS];
	const arbiterBase = ints[HEADER_ARBITER_BASE];
	const constraintBase = ints[HEADER_CONSTRAINT_BASE];
	const dt = f[HEADER_DT];

	for (let i = 0; i < iterations; i++) {
		for (let j = 0; j < arbiterCount; j++) {
			const r = INT_HEADER + j * RECORD_INTS;
			solveArbiter(f, ints[r], ints[r + 1], ints[r + 2], arbiterBase + j * ARBITER_SIZE);
		}

		for (let j = 0; j < constraintCount; j++) {
			const r = INT_HEADER + (arbiterCount + j) * RECORD_INTS;
			solveConstraint(f, ints[r], ints[r + 1], ints[r + 2], constraintBase + j * CONSTRAINT_SIZE, dt);
		}
	}
}

// The x and y of relativeVelocity(a, b, r1, r2).
function relativeVelocityX(f: Float64Array, a: number, b: number, r1y: number, r2y: number): number {
	return (f[b + BODY_VX] + -r2y * f[b + BODY_W]) - (f[a + BODY_VX] + -r1y * f[a + BODY_W]);
}

function relativeVelocityY(f: Float64Array, a: number, b: number, r1x: number, r2x: number): number {
	return (f[b + BODY_VY] + r2x * f[b + BODY_W]) - (f[a + BODY_VY] + r1x * f[a + BODY_W]);
}

function applyImpulses(
	f: Float64Array, a: number, b: number, r1x: number, r1y: number, r2x: number, r2y: number, jx: number, jy: number,
): void {
	const nx = -jx;
	const ny = -jy;
	const aMInv = f[a + BODY_M_INV];
	f[a + BODY_VX] += nx * aMInv;
	f[a + BODY_VY] += ny * aMInv;
	f[a + BODY_W] += f[a + BODY_I_INV] * (r1x * ny - r1y * nx);

	const bMInv = f[b + BODY_M_INV];
	f[b + BODY_VX] += jx * bMInv;
	f[b + BODY_VY] += jy * bMInv;
	f[b + BODY_W] += f[b + BODY_I_INV] * (r2x * jy - r2y * jx);
}

function applyBiasImpulses(
	f: Float64Array, a: number, b: number, r1x: number, r1y: number, r2x: number, r2y: number, jx: number, jy: number,
): void {
	const nx = -jx;
	const ny = -jy;
	const aMInv = f[a + BODY_M_INV];
	f[a + BODY_VBX] += nx * aMInv;
	f[a + BODY_VBY] += ny * aMInv;
	f[a + BODY_WB] += f[a + BODY_I_INV] * (r1x * ny - r1y * nx);

	const bMInv = f[b + BODY_M_INV];
	f[b + BODY_VBX] += jx * bMInv;
	f[b + BODY_VBY] += jy * bMInv;
	f[b + BODY_WB] += f[b + BODY_I_INV] * (r2x * jy - r2y * jx);
}

function applyRotaryImpulses(f: Float64Array, a: number, b: number, j: number): void {
	f[a + BODY_W] -= j * f[a + BODY_I_INV];
	f[b + BODY_W] += j * f[b + BODY_I_INV];
}

// Arbiter.applyImpulse()
function solveArbiter(f: Float64Array, a: number, b: number, count: number, o: number): void {
	const nx = f[o + ARB_N_X];
	const ny = f[o + ARB_N_Y];
	const surfaceVx = f[o + ARB_SURFACE_VX];
	const surfaceVy = f[o + ARB_SURFACE_VY];
	const friction = f[o + ARB_FRICTION];

	for (let i = 0; i < count; i++) {
		const c = o + ARB_HEADER + i * CONTACT_SIZE;
		const nMass = f[c + CON_N_MASS];
		const r1x = f[c + CON_R1_X];
		const r1y = f[c + CON_R1_Y];
		const r2x = f[c + CON_R2_X];
		const r2y = f[c + CON_R2_Y];

		const vb1x = f[a + BODY_VBX] + -r1y * f[a + BODY_WB];
		const vb1y = f[a + BODY_VBY] + r1x * f[a + BODY_WB];
		const vb2x = f[b + BODY_VBX] + -r2y * f[b + BODY_WB];
		const vb2y = f[b + BODY_VBY] + r2x * f[b + BODY_WB];
		const vrx = relativeVelocityX(f, a, b, r1y, r2y) + surfaceVx;
		const vry = relativeVelocityY(f, a, b, r1x, r2x) + surfaceVy;

		const vbn = (vb2x - vb1x) * nx + (vb2y - vb1y) * ny;
		const vrn = vrx * nx + vry * ny;
		const vrt = vrx * -ny + vry * nx;

		const jbn = (f[c + CON_BIAS] - vbn) * nMass;
		const jbnOld = f[c + CON_J_BIAS];
		const jBias = fmax(jbnOld + jbn, 0);
		f[c + CON_J_BIAS] = jBias;

		const jn = -(f[c + CON_BOUNCE] + vrn) * nMass;
		const jnOld = f[c + CON_JN_ACC];
		const jnAcc = fmax(jnOld + jn, 0);
		f[c + CON_JN_ACC] = jnAcc;

		const jtMax = friction * jnAcc;
		const jt = -vrt * f[c + CON_T_MASS];
		const jtOld = f[c + CON_JT_ACC];
		const jtAcc = fclamp(jtOld + jt, -jtMax, jtMax);
		f[c + CON_JT_ACC] = jtAcc;

		const jbDelta = jBias - jbnOld;
		applyBiasImpulses(f, a, b, r1x, r1y, r2x, r2y, nx * jbDelta, ny * jbDelta);

		const jnDelta = jnAcc - jnOld;
		const jtDelta = jtAcc - jtOld;
		applyImpulses(f, a, b, r1x, r1y, r2x, r2y, nx * jnDelta - ny * jtDelta, nx * jtDelta + ny * jnDelta);
	}
}

function solveConstraint(f: Float64Array, kind: SolverKind, a: number, b: number, o: number, dt: number): void {
	switch (kind) {
		case SolverKind.PinJoint: solvePinJoint(f, a, b, o, dt); return;
		case SolverKind.SlideJoint: solveSlideJoint(f, a, b, o, dt); return;
		case SolverKind.PivotJoint: solvePivotJoint(f, a, b, o, dt); return;
		case SolverKind.GrooveJoint: solveGrooveJoint(f, a, b, o, dt); return;
		case SolverKind.DampedSpring: solveDampedSpring(f, a, b, o); return;
		case SolverKind.DampedRotarySpring: solveDampedRotarySpring(f, a, b, o); return;
		case SolverKind.RotaryLimitJoint: solveRotaryLimitJoint(f, a, b, o, dt); return;
		case SolverKind.RatchetJoint: solveRatchetJoint(f, a, b, o, dt); return;
		case SolverKind.GearJoint: solveGearJoint(f, a, b, o, dt); return;
		case SolverKind.SimpleMotor: solveSimpleMotor(f, a, b, o, dt); return;
	}
}

function solvePinJoint(f: Float64Array, a: number, b: number, o: number, dt: number): void {
	const r1x = f[o + R1_X];
	const r1y = f[o + R1_Y];
	const r2x = f[o + R2_X];
	const r2y = f[o + R2_Y];
	const nx = f[o + PIN_N_X];
	const ny = f[o + PIN_N_Y];

	const vrn = relativeVelocityX(f, a, b, r1y, r2y) * nx + relativeVelocityY(f, a, b, r1x, r2x) * ny;

	const jnMax = f[o + PIN_MAX_FORCE] * dt;

	const jn = (f[o + PIN_BIAS] - vrn) * f[o + PIN_N_MASS];
	const jnOld = f[o + PIN_JN_ACC];
	const jnAcc = fclamp(jnOld + jn, -jnMax, jnMax);
	f[o + PIN_JN_ACC] = jnAcc;

	const jnDelta = jnAcc - jnOld;
	applyImpulses(f, a, b, r1x, r1y, r2x, r2y, nx * jnDelta, ny * jnDelta);
}

function solveSlideJoint(f: Float64Array, a: number, b: number, o: number, dt: number): void {
	const nx = f[o + PIN_N_X];
	const ny = f[o + PIN_N_Y];
	if (nx === 0 && ny === 0) return;

	const r1x = f[o + R1_X];
	const r1y = f[o + R1_Y];
	const r2x = f[o + R2_X];
	const r2y = f[o + R2_Y];

	const vrn = relativeVelocityX(f, a, b, r1y, r2y) * nx + relativeVelocityY(f, a, b, r1x, r2x) * ny;

	const jn = (f[o + PIN_BIAS] - vrn) * f[o + PIN_N_MASS];
	const jnOld = f[o + PIN_JN_ACC];
	const jnAcc = fclamp(jnOld + jn, -f[o + PIN_MAX_FORCE] * dt, 0);
	f[o + PIN_JN_ACC] = jnAcc;

	const jnDelta = jnAcc - jnOld;
	applyImpulses(f, a, b, r1x, r1y, r2x, r2y, nx * jnDelta, ny * jnDelta);
}

function solvePivotJoint(f: Float64Array, a: number, b: number, o: number, dt: number): void {
	const r1x = f[o + R1_X];
	const r1y = f[o + R1_Y];
	const r2x = f[o + R2_X];
	const r2y = f[o + R2_Y];

	const dx = f[o + PIVOT_BIAS_X] - relativeVelocityX(f, a, b, r1y, r2y);
	const dy = f[o + PIVOT_BIAS_Y] - relativeVelocityY(f, a, b, r1x, r2x);
	const jx = dx * f[o + PIVOT_K_A] + dy * f[o + PIVOT_K_B];
	const jy = dx * f[o + PIVOT_K_C] + dy * f[o + PIVOT_K_D];

	const jOldX = f[o + PIVOT_J_ACC_X];
	const jOldY = f[o + PIVOT_J_ACC_Y];
	let accX = jOldX + jx;
	let accY = jOldY + jy;

	// vclamp(jAcc, maxForce*dt)
	const jMax = f[o + PIVOT_MAX_FORCE] * dt;
	const lengthSq = accX * accX + accY * accY;
	if (lengthSq > jMax * jMax) {
		const scale = 1 / (Math.sqrt(lengthSq) + CPFLOAT_MIN);
		accX = accX * scale * jMax;
		accY = accY * scale * jMax;
	}
	f[o + PIVOT_J_ACC_X] = accX;
	f[o + PIVOT_J_ACC_Y] = accY;

	applyImpulses(f, a, b, r1x, r1y, r2x, r2y, accX - jOldX, accY - jOldY);
}

function solveGrooveJoint(f: Float64Array, a: number, b: number, o: number, dt: number): void {
	const r1x = f[o + R1_X];
	const r1y = f[o + R1_Y];
	const r2x = f[o + R2_X];
	const r2y = f[o + R2_Y];

	const dx = f[o + PIVOT_BIAS_X] - relativeVelocityX(f, a, b, r1y, r2y);
	const dy = f[o + PIVOT_BIAS_Y] - relativeVelocityY(f, a, b, r1x, r2x);
	const jx = dx * f[o + PIVOT_K_A] + dy * f[o + PIVOT_K_B];
	const jy = dx * f[o + PIVOT_K_C] + dy * f[o + PIVOT_K_D];

	const jOldX = f[o + PIVOT_J_ACC_X];
	const jOldY = f[o + PIVOT_J_ACC_Y];
	let accX = jOldX + jx;
	let accY = jOldY + jy;

	// grooveConstrain(): project onto the groove unless the impulse pushes into its clamped end.
	const tnx = f[o + GROOVE_TN_X];
	const tny = f[o + GROOVE_TN_Y];
	if (!(f[o + GROOVE_CLAMP] * (accX * tny - accY * tnx) > 0)) {
		const t = (accX * tnx + accY * tny) / (tnx * tnx + tny * tny);
		accX = tnx * t;
		accY = tny * t;
	}

	const jMax = f[o + PIVOT_MAX_FORCE] * dt;
	const lengthSq = accX * accX + accY * accY;
	if (lengthSq > jMax * jMax) {
		const scale = 1 / (Math.sqrt(lengthSq) + CPFLOAT_MIN);
		accX = accX * scale * jMax;
		accY = accY * scale * jMax;
	}
	f[o + PIVOT_J_ACC_X] = accX;
	f[o + PIVOT_J_ACC_Y] = accY;

	applyImpulses(f, a, b, r1x, r1y, r2x, r2y, accX - jOldX, accY - jOldY);
}

function solveDampedSpring(f: Float64Array, a: number, b: number, o: number): void {
	const r1x = f[o + R1_X];
	const r1y = f[o + R1_Y];
	const r2x = f[o + R2_X];
	const r2y = f[o + R2_Y];
	const nx = f[o + SPRING_N_X];
	const ny = f[o + SPRING_N_Y];

	const vrn = relativeVelocityX(f, a, b, r1y, r2y) * nx + relativeVelocityY(f, a, b, r1x, r2x) * ny;

	const vDamp = (f[o + SPRING_TARGET_VRN] - vrn) * f[o + SPRING_V_COEF];
	f[o + SPRING_TARGET_VRN] = vrn + vDamp;

	const jDamp = vDamp * f[o + SPRING_N_MASS];
	f[o + SPRING_J_ACC] += jDamp;
	applyImpulses(f, a, b, r1x, r1y, r2x, r2y, nx * jDamp, ny * jDamp);
}

function solveDampedRotarySpring(f: Float64Array, a: number, b: number, o: number): void {
	const wrn = f[a + BODY_W] - f[b + BODY_W];

	const wDamp = (f[o + ROTARY_SPRING_TARGET_WRN] - wrn) * f[o + ROTARY_SPRING_W_COEF];
	f[o + ROTARY_SPRING_TARGET_WRN] = wrn + wDamp;

	const jDamp = wDamp * f[o + I_SUM];
	f[o + J_ACC] += jDamp;

	f[a + BODY_W] += jDamp * f[a + BODY_I_INV];
	f[b + BODY_W] -= jDamp * f[b + BODY_I_INV];
}

function solveRotaryLimitJoint(f: Float64Array, a: number, b: number, o: number, dt: number): void {
	const bias = f[o + ROTARY_BIAS];
	if (bias === 0) return;

	const wr = f[b + BODY_W] - f[a + BODY_W];

	const jMax = f[o + MAX_FORCE] * dt;

	const j = -(bias + wr) * f[o + I_SUM];
	const jOld = f[o + J_ACC];
	const jAcc = bias < 0 ? fclamp(jOld + j, 0, jMax) : fclamp(jOld + j, -jMax, 0);
	f[o + J_ACC] = jAcc;

	applyRotaryImpulses(f, a, b, jAcc - jOld);
}

function solveRatchetJoint(f: Float64Array, a: number, b: number, o: number, dt: number): void {
	const bias = f[o + ROTARY_BIAS];
	if (bias === 0) return;

	const wr = f[b + BODY_W] - f[a + BODY_W];
	const ratchet = f[o + RATCHET];

	const jMax = f[o + MAX_FORCE] * dt;

	const j = -(bias + wr) * f[o + I_SUM];
	const jOld = f[o + J_ACC];
	const jAcc = fclamp((jOld + j) * ratchet, 0, jMax * fabs(ratchet)) / ratchet;
	f[o + J_ACC] = jAcc;

	applyRotaryImpulses(f, a, b, jAcc - jOld);
}

function solveGearJoint(f: Float64Array, a: number, b: number, o: number, dt: number): void {
	const wr = f[b + BODY_W] * f[o + GEAR_RATIO] - f[a + BODY_W];

	const jMax = f[o + MAX_FORCE] * dt;

	const j = (f[o + ROTARY_BIAS] - wr) * f[o + I_SUM];
	const jOld = f[o + J_ACC];
	const jAcc = fclamp(jOld + j, -jMax, jMax);
	f[o + J_ACC] = jAcc;

	const jDelta = jAcc - jOld;
	f[a + BODY_W] -= jDelta * f[a + BODY_I_INV] * f[o + GEAR_RATIO_INV];
	f[b + BODY_W] += jDelta * f[b + BODY_I_INV];
}

function solveSimpleMotor(f: Float64Array, a: number, b: number, o: number, dt: number): void {
	const wr = f[b + BODY_W] - f[a + BODY_W] + f[o + MOTOR_RATE];

	const jMax = f[o + MAX_FORCE] * dt;

	const j = -wr * f[o + I_SUM];
	const jOld = f[o + J_ACC];
	const jAcc = fclamp(jOld + j, -jMax, jMax);
	f[o + J_ACC] = jAcc;

	applyRotaryImpulses(f, a, b, jAcc - jOld);
}
