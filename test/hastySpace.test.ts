import assert from 'node:assert/strict';
import { describe, test } from 'node:test';
import { Worker } from 'node:worker_threads';
import {
	COMMAND_EXIT, COMMAND_SOLVE, CONTROL_COMMAND, CONTROL_DONE, CONTROL_LENGTH, CONTROL_READY, CONTROL_SEQ, SolverBuffers, solvePacked,
} from '../src/hastySolver.js';
import {
	Body, CircleShape, type Constraint, DampedRotarySpring, DampedSpring, GearJoint, GrooveJoint, HastySpace, PinJoint, PivotJoint,
	PolyShape, RatchetJoint, RotaryLimitJoint, SegmentShape, SimpleMotor, SlideJoint, Space, momentForBox, momentForCircle, v, vzero,
} from '../src/index.js';

const DT = 1 / 60;

/** A PinJoint with its own applyImpulse(), which the shared-memory solver can't run. */
class CustomPinJoint extends PinJoint {
	override applyImpulse(dt: number): void {
		super.applyImpulse(dt);
	}
}

/** Solves every step with the shared-memory solver on the calling thread. */
class PackedSpace extends Space {
	private readonly buffers = new SolverBuffers();

	protected override solveImpulses(dt: number): void {
		assert.equal(this.buffers.pack(this.arbiters, this.constraints, dt, this.iterations), true);
		solvePacked(this.buffers.intView, this.buffers.floatView);
		this.buffers.unpack(this.arbiters, this.constraints);
	}
}

/**
 * A pyramid of 45 boxes pushed by a kinematic body on a moving, bouncy floor, and every joint
 * type between pairs of hanging boxes. Settled, it has about 80 arbiters and 30 constraints.
 */
function buildScene(space: Space, extraJoint?: (a: Body, b: Body) => Constraint): Body[] {
	space.setGravity(v(0, -100));
	const staticBody = space.getStaticBody();

	const ground = space.addShape(new SegmentShape(staticBody, v(-600, 0), v(600, 0), 0));
	ground.setFriction(1);
	ground.setElasticity(0.5);
	ground.setSurfaceVelocity(v(4, 0));

	const bodies: Body[] = [];
	const addBox = (x: number, y: number, size: number): Body => {
		const body = space.addBody(new Body(1, momentForBox(1, size, size)));
		body.setPosition(v(x, y));
		const shape = space.addShape(PolyShape.box(body, size, size, 0));
		shape.setFriction(0.7);
		shape.setElasticity(0.2);
		bodies.push(body);
		return body;
	};

	for (let row = 0; row < 9; row++) {
		for (let i = 0; i < 9 - row; i++) {
			addBox(-200 + (i - (8 - row) / 2) * 21, 10.5 + row * 21, 20);
		}
	}

	const pusher = space.addBody(Body.newKinematic());
	pusher.setPosition(v(-330, 15));
	pusher.setVelocity(v(10, 0));
	space.addShape(PolyShape.box(pusher, 20, 30, 0)).setFriction(0.5);

	const joints: ((a: Body, b: Body) => Constraint)[] = [
		(a, b) => new PinJoint(a, b, v(5, 0), v(-5, 0)),
		(a, b) => new SlideJoint(a, b, v(5, 0), v(-5, 0), 10, 15),
		(a, b) => new PivotJoint(a, b, v(15, 0), v(-15, 0)),
		(a, b) => new GrooveJoint(a, b, v(15, 10), v(15, -10), v(-15, 0)),
		(a, b) => new DampedSpring(a, b, v(5, 0), v(-5, 0), 20, 50, 0.5),
		(a, b) => new DampedRotarySpring(a, b, 0, 3000, 60),
		(a, b) => new RotaryLimitJoint(a, b, -Math.PI / 4, Math.PI / 4),
		(a, b) => new RatchetJoint(a, b, 0, Math.PI / 4),
		(a, b) => new GearJoint(a, b, 0, 2),
		(a, b) => new SimpleMotor(a, b, Math.PI),
	];
	if (extraJoint) joints.push(extraJoint);

	// Off-center pivots, spinning boxes and low force limits, so every joint's solver and its
	// clamps have work to do.
	joints.forEach((makeJoint, k) => {
		const x = 100 + k * 50;
		const a = addBox(x, 300, 10);
		const b = addBox(x + 30, 300, 10);
		b.setAngularVelocity(k % 2 === 0 ? 4 : -4);
		space.addConstraint(PivotJoint.fromPivot(staticBody, a, v(x - 4, 302)));
		space.addConstraint(new PinJoint(a, b, v(3, 0), v(-3, 0)));
		space.addConstraint(makeJoint(a, b)).setMaxForce(k % 2 === 0 ? 30 : 300);
	});

	return bodies;
}

/** Positions, velocities and joint impulses: everything the solver affects. */
function snapshot(space: Space, bodies: readonly Body[]): number[] {
	const state = bodies.flatMap(body => [body.p.x, body.p.y, body.a, body.v.x, body.v.y, body.w]);
	space.eachConstraint(constraint => { state.push(constraint.getImpulse()); });
	return state;
}

/** Steps both spaces and requires bit-identical state after every step. */
function assertSameSteps(expected: Space, actual: Space, buildExtra?: (a: Body, b: Body) => Constraint): void {
	const expectedBodies = buildScene(expected, buildExtra);
	const actualBodies = buildScene(actual, buildExtra);
	for (let step = 0; step < 300; step++) {
		expected.step(DT);
		actual.step(DT);
		assert.deepEqual(snapshot(actual, actualBodies), snapshot(expected, expectedBodies), `step ${step}`);
	}
}

describe('shared-memory solver', () => {
	test('matches the object solver bit for bit with every joint type', () => {
		assertSameSteps(new Space(), new PackedSpace());
	});

	test('refuses joints that override applyImpulse()', () => {
		const a = new Body(1, 1);
		const b = new Body(1, 1);
		const buffers = new SolverBuffers();
		assert.equal(buffers.pack([], [new CustomPinJoint(a, b, vzero, v(1, 0))], DT, 10), false);
		assert.equal(buffers.pack([], [new PinJoint(a, b, vzero, v(1, 0))], DT, 10), true);
	});

	test('the worker solves the shared buffers and follows them as they grow', async () => {
		const space = new Space();
		buildScene(space);
		for (let step = 0; step < 30; step++) space.step(DT);

		const buffers = new SolverBuffers();
		const controlBuffer = new SharedArrayBuffer(CONTROL_LENGTH * Int32Array.BYTES_PER_ELEMENT);
		const control = new Int32Array(controlBuffer);
		const worker = new Worker(new URL('../src/hastyWorker.js', import.meta.url));
		worker.postMessage({ control: controlBuffer, ints: buffers.ints, floats: buffers.floats });
		assert.notEqual(Atomics.wait(control, CONTROL_READY, 0, 10_000), 'timed-out');

		// Only the worker solves, so its result must match solving a copy here.
		const assertWorkerSolves = (seq: number): void => {
			assert.equal(buffers.pack(space.arbiters, space.constraints, DT, 1), true);
			const expected = buffers.floatView.slice();
			solvePacked(buffers.intView, expected);

			Atomics.store(control, CONTROL_COMMAND, COMMAND_SOLVE);
			Atomics.store(control, CONTROL_SEQ, seq);
			Atomics.notify(control, CONTROL_SEQ);
			assert.notEqual(Atomics.wait(control, CONTROL_DONE, seq - 1, 10_000), 'timed-out');
			assert.deepEqual(Array.from(buffers.floatView), Array.from(expected));
		};

		try {
			assertWorkerSolves(1);
			const firstBytes = buffers.floats.byteLength;

			for (let row = 0; row < 30; row++) {
				for (let i = 0; i < 30 - row; i++) {
					const body = space.addBody(new Body(1, momentForBox(1, 20, 20)));
					body.setPosition(v(-1500 + (i - (29 - row) / 2) * 21, 10.5 + row * 21));
					space.addShape(PolyShape.box(body, 20, 20, 0)).setFriction(0.7);
				}
			}
			space.addShape(new SegmentShape(space.getStaticBody(), v(-2000, 0), v(-1000, 0), 0)).setFriction(1);
			for (let step = 0; step < 30; step++) space.step(DT);

			assertWorkerSolves(2);
			assert.ok(buffers.floats.byteLength > firstBytes, `buffers stayed at ${firstBytes} bytes`);
		} finally {
			Atomics.store(control, CONTROL_COMMAND, COMMAND_EXIT);
			Atomics.store(control, CONTROL_SEQ, 3);
			Atomics.notify(control, CONTROL_SEQ);
			await worker.terminate();
		}
	});
});

describe('HastySpace', () => {
	test('steps exactly like Space on one thread', () => {
		const hasty = new HastySpace();
		assert.equal(hasty.getThreads(), 1);
		assertSameSteps(new Space(), hasty);
	});

	test('runs half the solver iterations on the worker with two threads', () => {
		const hasty = new HastySpace();
		hasty.setThreads(2);
		try {
			assert.equal(hasty.getThreads(), 2);

			// With one iteration per thread, the result matches a single-threaded space only if the
			// worker contributed nothing.
			const single = new Space();
			single.setIterations(1);
			hasty.setIterations(1);
			const singleBodies = buildScene(single);
			const hastyBodies = buildScene(hasty);
			for (let step = 0; step < 120; step++) {
				single.step(DT);
				hasty.step(DT);
			}
			assert.notDeepEqual(snapshot(hasty, hastyBodies), snapshot(single, singleBodies));
		} finally {
			hasty.free();
		}
	});

	test('keeps the pyramid standing with two threads', () => {
		const hasty = new HastySpace();
		hasty.setThreads(2);
		try {
			const single = new Space();
			const singleBodies = buildScene(single);
			const hastyBodies = buildScene(hasty);
			for (let step = 0; step < 180; step++) {
				single.step(DT);
				hasty.step(DT);
			}

			// The top of the pyramid is the 45th box. The racing threads leave it about 0.3 lower
			// than one thread does; a collapse would drop it by about 100.
			const top = hastyBodies[44].getPosition();
			const singleTop = singleBodies[44].getPosition();
			assert.ok(Math.abs(top.y - singleTop.y) < 2, `top box at y ${top.y}, single-threaded at ${singleTop.y}`);
			assert.ok(hastyBodies.every(body => Number.isFinite(body.p.x) && Number.isFinite(body.p.y)));
		} finally {
			hasty.free();
		}
	});

	test('steps exactly like Space with two threads below 50 arbiters and constraints', () => {
		const hasty = new HastySpace();
		hasty.setThreads(2);
		try {
			const spaces = [new Space(), hasty];
			const balls = spaces.map(space => {
				space.setGravity(v(0, -100));
				space.addShape(new SegmentShape(space.getStaticBody(), v(-100, 0), v(100, 0), 0)).setFriction(1);
				return [-30, 0, 30].map(x => {
					const body = space.addBody(new Body(1, momentForCircle(1, 0, 10, vzero)));
					body.setPosition(v(x, 20 + x));
					space.addShape(new CircleShape(body, 10, vzero)).setFriction(0.5);
					return body;
				});
			});
			for (let step = 0; step < 120; step++) {
				spaces.forEach(space => space.step(DT));
				assert.deepEqual(snapshot(hasty, balls[1]), snapshot(spaces[0], balls[0]), `step ${step}`);
			}
		} finally {
			hasty.free();
		}
	});

	test('solves on one thread when a joint overrides applyImpulse()', () => {
		const hasty = new HastySpace();
		hasty.setThreads(2);
		try {
			assertSameSteps(new Space(), hasty, (a, b) => new CustomPinJoint(a, b, v(5, 0), v(-5, 0)));
		} finally {
			hasty.free();
		}
	});

	test('setThreads() clamps to 2 threads and free() returns to one', () => {
		const hasty = new HastySpace();
		assert.throws(() => hasty.setThreads(-1), /non-negative integer/);
		assert.throws(() => hasty.setThreads(1.5), /non-negative integer/);

		hasty.setThreads(8);
		assert.equal(hasty.getThreads(), 2);
		hasty.setThreads(0);
		assert.equal(hasty.getThreads(), Math.min(navigator.hardwareConcurrency, 2));
		hasty.setThreads(1);
		assert.equal(hasty.getThreads(), 1);

		hasty.setThreads(2);
		hasty.free();
		assert.equal(hasty.getThreads(), 1);
		buildScene(hasty);
		hasty.step(DT);
	});
});
