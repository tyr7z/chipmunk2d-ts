import assert from 'node:assert/strict';
import { describe, it } from 'node:test';

import { Body } from '../src/body.js';
import type { Constraint } from '../src/constraint.js';
import { DampedRotarySpring } from '../src/constraints/dampedRotarySpring.js';
import { DampedSpring } from '../src/constraints/dampedSpring.js';
import { GearJoint } from '../src/constraints/gearJoint.js';
import { GrooveJoint } from '../src/constraints/grooveJoint.js';
import { PinJoint } from '../src/constraints/pinJoint.js';
import { PivotJoint } from '../src/constraints/pivotJoint.js';
import { RatchetJoint } from '../src/constraints/ratchetJoint.js';
import { RotaryLimitJoint } from '../src/constraints/rotaryLimitJoint.js';
import { SimpleMotor } from '../src/constraints/simpleMotor.js';
import { SlideJoint } from '../src/constraints/slideJoint.js';
import { normalRelativeVelocity, relativeVelocity } from '../src/impulse.js';
import { fabs, fmax, fmin } from '../src/types.js';
import { type Vect, v, vadd, vdist, vforangle, vlength, vmult, vnormalize, vperp, vsub, vzero } from '../src/vect.js';

const dt = 1 / 60;
const iterations = 10;

function dynamicBody(mass: number, moment: number, position: Vect, velocity = vzero, angularVelocity = 0): Body {
	const body = new Body(mass, moment);
	body.setPosition(position);
	body.setVelocity(velocity);
	body.setAngularVelocity(angularVelocity);
	return body;
}

// The solver part of a space step: warm start with the previous step's impulse, then iterate.
function solve(joint: Constraint): void {
	joint.preStep(dt);
	joint.applyCachedImpulse(1);
	for (let i = 0; i < iterations; i++) joint.applyImpulse(dt);
}

function step(joint: Constraint, ...dynamicBodies: Body[]): void {
	solve(joint);
	for (const body of dynamicBodies) body.updatePosition(dt);
}

function anchorDistance(joint: PinJoint | PivotJoint): number {
	return vdist(joint.a.localToWorld(joint.anchorA), joint.b.localToWorld(joint.anchorB));
}

describe('PinJoint', () => {
	it('measures the distance between the world anchors when created', () => {
		const a = dynamicBody(1, 1, v(0, 0));
		a.setAngle(Math.PI / 2);
		const b = dynamicBody(1, 1, v(10, 0));
		const joint = new PinJoint(a, b, v(1, 0), v(-1, 0.5));

		// anchorA rotates to (0, 1), anchorB sits at (9, 0.5).
		assert.ok(fabs(joint.getDist() - Math.sqrt(81.25)) < 1e-12, `dist ${joint.getDist()}`);
	});

	it('holds the anchor distance between two moving, spinning bodies', () => {
		const a = dynamicBody(1, 1, v(0, 0), v(0, 5), 1);
		const b = dynamicBody(2, 3, v(10, 0), v(3, -4), -2);
		const joint = new PinJoint(a, b, v(1, 0), v(-1, 0.5));

		let maxError = 0;
		for (let i = 0; i < 240; i++) {
			solve(joint);
			// A single scalar constraint is solved exactly by the first iteration.
			assert.ok(fabs(normalRelativeVelocity(a, b, joint.r1, joint.r2, joint.n) - joint.bias) < 1e-12);
			a.updatePosition(dt);
			b.updatePosition(dt);
			maxError = fmax(maxError, fabs(anchorDistance(joint) - joint.getDist()));
		}

		// The constraint is linearized per step, so rotation drifts the distance slightly until
		// the bias (10% of the error per 1/60 s) catches up. Measured max: 0.0186.
		assert.ok(maxError < 0.02, `max distance error ${maxError}`);
	});
});

describe('SlideJoint', () => {
	it('applies no impulse while the distance is within [min, max]', () => {
		const a = Body.newStatic();
		const b = dynamicBody(1, 1, v(5, 0), v(0.5, 0));
		const joint = new SlideJoint(a, b, vzero, vzero, 4, 6);

		for (let i = 0; i < 10; i++) step(joint, b);

		assert.deepEqual(b.v, v(0.5, 0));
		assert.equal(joint.getImpulse(), 0);
	});

	for (const [limit, speed] of [['max', 8], ['min', -8]] as const) {
		it(`stops the anchors at ${limit}`, () => {
			const a = Body.newStatic();
			const b = dynamicBody(1, 1, v(5, 0), v(speed, 0));
			const joint = new SlideJoint(a, b, vzero, vzero, 4, 6);

			let minDist = Infinity;
			let maxDist = -Infinity;
			for (let i = 0; i < 60; i++) {
				step(joint, b);
				const dist = vlength(b.p);
				minDist = fmin(minDist, dist);
				maxDist = fmax(maxDist, dist);
			}

			// The joint only acts once a limit is passed, so it overshoots by at most one step of motion.
			const overshoot = fabs(speed) * dt;
			assert.ok(minDist >= 4 - overshoot - 1e-12, `min distance ${minDist}`);
			assert.ok(maxDist <= 6 + overshoot + 1e-12, `max distance ${maxDist}`);
			assert.ok(limit === 'max' ? maxDist > 6 : minDist < 4, 'the limit was never reached');
			assert.ok(b.v.x * speed < 0, `velocity ${b.v.x} was not turned back`);
		});
	}
});

describe('PivotJoint', () => {
	it('fromPivot() puts both anchors on the world pivot', () => {
		const a = dynamicBody(1, 1, v(1, 2));
		a.setAngle(0.7);
		const b = dynamicBody(1, 1, v(-3, 0.5));
		b.setAngle(-1.9);
		const pivot = v(0.5, -1);
		const joint = PivotJoint.fromPivot(a, b, pivot);

		assert.ok(vdist(a.localToWorld(joint.getAnchorA()), pivot) < 1e-12);
		assert.ok(vdist(b.localToWorld(joint.getAnchorB()), pivot) < 1e-12);
	});

	it('keeps the anchors together between two moving, spinning bodies', () => {
		const a = dynamicBody(1, 1, v(0, 0), v(1, 3), 2);
		const b = dynamicBody(2, 2, v(4, 0), v(-2, 0), -1);
		const joint = PivotJoint.fromPivot(a, b, v(2, 0));

		let maxError = 0;
		for (let i = 0; i < 240; i++) {
			solve(joint);
			// The 2x2 mass tensor solves the point constraint exactly in one iteration.
			assert.ok(vdist(relativeVelocity(a, b, joint.r1, joint.r2), joint.bias) < 1e-12);
			a.updatePosition(dt);
			b.updatePosition(dt);
			maxError = fmax(maxError, anchorDistance(joint));
		}

		// Linearization drift as for the pin joint. Measured max: 0.0091.
		assert.ok(maxError < 0.01, `max anchor separation ${maxError}`);
	});
});

describe('GrooveJoint', () => {
	it('keeps the anchor on the groove and stops it at the end', () => {
		const a = Body.newStatic();
		a.setPosition(v(2, 1));
		a.setAngle(Math.PI / 6);
		const along = vforangle(Math.PI / 6);
		const speedAlong = 3;
		const b = dynamicBody(1, 1, a.localToWorld(vzero), vadd(vmult(along, speedAlong), vmult(vperp(along), 4)));
		const joint = new GrooveJoint(a, b, v(-5, 0), v(5, 0), vzero);

		let maxOffGroove = 0;
		let minX = Infinity;
		let maxX = -Infinity;
		for (let i = 0; i < 240; i++) {
			step(joint, b);
			const anchor = a.worldToLocal(b.localToWorld(joint.getAnchorB()));
			maxOffGroove = fmax(maxOffGroove, fabs(anchor.y));
			minX = fmin(minX, anchor.x);
			maxX = fmax(maxX, anchor.x);
		}

		assert.ok(maxOffGroove < 1e-12, `max distance off the groove ${maxOffGroove}`);
		assert.ok(minX >= -5, `min x ${minX}`);
		assert.ok(maxX > 5, 'the end of the groove was never reached');
		assert.ok(maxX <= 5 + speedAlong * dt + 1e-12, `max x ${maxX}`);
	});
});

describe('SimpleMotor', () => {
	it('drives the relative angular velocity to its rate', () => {
		const a = dynamicBody(1, 2, vzero, vzero, 0);
		const b = dynamicBody(1, 3, vzero, vzero, 1);
		const joint = new SimpleMotor(a, b, 2);
		const angularMomentum = (): number => a.i * a.w + b.i * b.w;
		const initialMomentum = angularMomentum();

		for (let i = 0; i < 60; i++) {
			step(joint, a, b);
			assert.ok(fabs(a.w - b.w - 2) < 1e-12, `a.w - b.w = ${a.w - b.w}`);
			assert.ok(fabs(angularMomentum() - initialMomentum) < 1e-12);
		}
	});
});

describe('GearJoint', () => {
	it('holds the angular velocity ratio and the phase', () => {
		const a = dynamicBody(1, 1, vzero, vzero, 1);
		a.setAngle(0.3);
		const b = dynamicBody(1, 2, vzero, vzero, 0);
		b.setAngle(0.2);
		const ratio = 2;
		const phase = b.a * ratio - a.a;
		const joint = new GearJoint(a, b, phase, ratio);

		for (let i = 0; i < 120; i++) {
			step(joint, a, b);
			assert.ok(fabs(b.w * ratio - a.w) < 1e-12, `b.w * ratio - a.w = ${b.w * ratio - a.w}`);
			assert.ok(fabs(b.a * ratio - a.a - phase) < 1e-12);
		}
		assert.notEqual(a.w, 1, 'the joint never acted');
	});
});

describe('RotaryLimitJoint', () => {
	for (const angularVelocity of [5, -5]) {
		it(`keeps the relative angle within its limits turning at ${angularVelocity} rad/s`, () => {
			const a = Body.newStatic();
			const b = dynamicBody(1, 1, vzero, vzero, angularVelocity);
			const joint = new RotaryLimitJoint(a, b, -1, 1);

			let minAngle = Infinity;
			let maxAngle = -Infinity;
			for (let i = 0; i < 120; i++) {
				step(joint, b);
				minAngle = fmin(minAngle, b.a - a.a);
				maxAngle = fmax(maxAngle, b.a - a.a);
			}

			// Overshoot is bounded by one step of rotation, as for the slide joint.
			const overshoot = fabs(angularVelocity) * dt;
			assert.ok(minAngle >= -1 - overshoot - 1e-12, `min angle ${minAngle}`);
			assert.ok(maxAngle <= 1 + overshoot + 1e-12, `max angle ${maxAngle}`);
			assert.ok(b.w * angularVelocity < 0, `angular velocity ${b.w} was not turned back`);
		});
	}
});

describe('RatchetJoint', () => {
	it('turns freely forward and stops at the last tooth when turned back', () => {
		const a = Body.newStatic();
		const b = dynamicBody(1, 1, vzero, vzero, 3);
		const joint = new RatchetJoint(a, b, 0, 0.5);

		for (let i = 0; i < 56; i++) {
			step(joint, b);
			assert.equal(b.w, 3);
			assert.equal(joint.getImpulse(), 0);
		}
		// The last tooth below the 2.75 radians reached at the final preStep.
		assert.equal(joint.getAngle(), 2.5);

		const reverseSpeed = 4;
		b.setAngularVelocity(-reverseSpeed);
		let minAngle = Infinity;
		for (let i = 0; i < 60; i++) {
			step(joint, b);
			minAngle = fmin(minAngle, b.a);
		}

		assert.ok(minAngle < 2.5, 'the tooth was never reached');
		assert.ok(minAngle >= 2.5 - reverseSpeed * dt - 1e-12, `min angle ${minAngle}`);
		assert.ok(b.w > 0, `angular velocity ${b.w} was not turned back`);
	});
});

describe('DampedSpring', () => {
	it('pulls stretched bodies toward the rest length', () => {
		const a = Body.newStatic();
		const b = dynamicBody(1, 1, v(10, 0));
		// Critically damped for a unit mass: damping = 2 * sqrt(stiffness).
		const joint = new DampedSpring(a, b, vzero, vzero, 5, 100, 20);

		let previousDist = vlength(b.p);
		for (let i = 0; i < 300; i++) {
			step(joint, b);
			const dist = vlength(b.p);
			assert.ok(dist <= previousDist, `step ${i}: distance grew from ${previousDist} to ${dist}`);
			previousDist = dist;
		}
		assert.ok(fabs(previousDist - 5) < 1e-9, `final distance ${previousDist}`);
	});

	it('reports the signed impulse along the spring', () => {
		const a = Body.newStatic();
		const b = dynamicBody(1, 1, v(10, 0));
		const joint = new DampedSpring(a, b, vzero, vzero, 5, 100, 20);

		step(joint, b);

		// The C library returns jAcc itself, not its absolute value: a pulling spring is negative.
		assert.ok(joint.getImpulse() < 0, `impulse ${joint.getImpulse()}`);
		assert.equal(joint.getImpulse(), joint.jAcc);
	});

	it('takes its force from the spring force callback', () => {
		const a = Body.newStatic();
		const b = dynamicBody(1, 1, v(10, 0));
		const joint = new DampedSpring(a, b, vzero, vzero, 5, 100, 0);
		const calls: [DampedSpring, number][] = [];
		joint.setSpringForceFunc((spring, dist) => {
			calls.push([spring, dist]);
			return 7;
		});

		joint.preStep(dt);

		assert.deepEqual(calls, [[joint, 10]]);
		assert.equal(joint.getImpulse(), 7 * dt);
	});
});

describe('DampedRotarySpring', () => {
	it('turns the bodies toward the rest angle', () => {
		const a = Body.newStatic();
		const b = dynamicBody(1, 1, vzero);
		// The relative angle of this joint is a.a - b.a, so b settles at -restAngle.
		const joint = new DampedRotarySpring(a, b, 0.5, 50, 15);

		for (let i = 0; i < 300; i++) step(joint, b);

		assert.ok(fabs(a.a - b.a - 0.5) < 1e-6, `relative angle ${a.a - b.a}`);
	});

	it('takes its torque from the spring torque callback', () => {
		const a = Body.newStatic();
		a.setAngle(0.25);
		const b = dynamicBody(1, 1, vzero);
		b.setAngle(1);
		const joint = new DampedRotarySpring(a, b, 0, 50, 0);
		const calls: [DampedRotarySpring, number][] = [];
		joint.setSpringTorqueFunc((spring, relativeAngle) => {
			calls.push([spring, relativeAngle]);
			return 3;
		});

		joint.preStep(dt);

		assert.deepEqual(calls, [[joint, -0.75]]);
		assert.equal(joint.getImpulse(), 3 * dt);
		assert.equal(b.w, 3 * dt);
	});
});

interface LoadedJoint {
	joint: Constraint;
	dynamicBodies: Body[];
	/** The raw accumulated impulse of joints that accumulate a scalar. */
	signedImpulse?: () => number;
}

// Each joint is set up working against the bodies' motion, with a negative scalar accumulator
// where it has one.
const loadedJoints: Record<string, () => LoadedJoint> = {
	PinJoint: () => {
		const b = dynamicBody(1, 1, v(5, 0), v(4, 0));
		const joint = new PinJoint(Body.newStatic(), b, vzero, vzero);
		return { joint, dynamicBodies: [b], signedImpulse: () => joint.jnAcc };
	},
	SlideJoint: () => {
		const b = dynamicBody(1, 1, v(6.5, 0), v(4, 0));
		const joint = new SlideJoint(Body.newStatic(), b, vzero, vzero, 4, 6);
		return { joint, dynamicBodies: [b], signedImpulse: () => joint.jnAcc };
	},
	PivotJoint: () => {
		const b = dynamicBody(1, 1, v(1, 1), v(4, -3));
		const joint = PivotJoint.fromPivot(Body.newStatic(), b, v(1, 1));
		return { joint, dynamicBodies: [b] };
	},
	GrooveJoint: () => {
		const b = dynamicBody(1, 1, vzero, v(1, 4));
		const joint = new GrooveJoint(Body.newStatic(), b, v(-5, 0), v(5, 0), vzero);
		return { joint, dynamicBodies: [b] };
	},
	RotaryLimitJoint: () => {
		const b = dynamicBody(1, 1, vzero, vzero, 3);
		b.setAngle(1.2);
		const joint = new RotaryLimitJoint(Body.newStatic(), b, -1, 1);
		return { joint, dynamicBodies: [b], signedImpulse: () => joint.jAcc };
	},
	RatchetJoint: () => {
		const b = dynamicBody(1, 1, vzero, vzero, 3);
		const joint = new RatchetJoint(Body.newStatic(), b, 0, -0.5);
		// A negative ratchet turns freely toward negative angles; b is already past the tooth at 0.
		b.setAngle(0.3);
		return { joint, dynamicBodies: [b], signedImpulse: () => joint.jAcc };
	},
	GearJoint: () => {
		const a = dynamicBody(1, 1, vzero, vzero, 0);
		const b = dynamicBody(1, 1, vzero, vzero, 1);
		const joint = new GearJoint(a, b, 0, 1);
		return { joint, dynamicBodies: [a, b], signedImpulse: () => joint.jAcc };
	},
	SimpleMotor: () => {
		const a = dynamicBody(1, 1, vzero, vzero, 0);
		const b = dynamicBody(1, 1, vzero, vzero, 1);
		const joint = new SimpleMotor(a, b, 1);
		return { joint, dynamicBodies: [a, b], signedImpulse: () => joint.jAcc };
	},
};

describe('getImpulse', () => {
	for (const [name, load] of Object.entries(loadedJoints)) {
		it(`${name} reports a non-negative impulse magnitude`, () => {
			const { joint, dynamicBodies, signedImpulse } = load();

			// One step: once the bodies' motion is absorbed the accumulated impulse falls back to ~0.
			step(joint, ...dynamicBodies);

			assert.ok(joint.getImpulse() > 0, `impulse ${joint.getImpulse()}`);
			if (signedImpulse) {
				assert.ok(signedImpulse() < 0, `accumulated impulse ${signedImpulse()}`);
				assert.equal(joint.getImpulse(), -signedImpulse());
			}
		});
	}
});

describe('maxForce', () => {
	for (const [name, load] of Object.entries(loadedJoints)) {
		it(`${name} clamps the accumulated impulse to maxForce * dt`, () => {
			const { joint, dynamicBodies } = load();
			const maxForce = 1;
			joint.setMaxForce(maxForce);

			for (let i = 0; i < 3; i++) {
				step(joint, ...dynamicBodies);
				// Scalar joints clamp exactly; vector joints rescale to the limit, within rounding.
				assert.ok(fabs(joint.getImpulse() - maxForce * dt) < 1e-15, `impulse ${joint.getImpulse()}`);
			}
		});
	}
});

function assertRoundTrip<T>(joint: Constraint, get: () => T, set: (value: T) => void, value: T): void {
	joint.a.sleeping.idleTime = 1;
	joint.b.sleeping.idleTime = 1;
	set(value);
	assert.equal(get(), value);
	assert.equal(joint.a.sleeping.idleTime, 0, 'the setter did not wake body a');
	assert.equal(joint.b.sleeping.idleTime, 0, 'the setter did not wake body b');
}

describe('accessors', () => {
	const a = dynamicBody(1, 1, v(0, 0));
	const b = dynamicBody(1, 1, v(3, 4));
	const anchor = v(0.25, -0.5);

	it('PinJoint', () => {
		const joint = new PinJoint(a, b, vzero, vzero);
		assert.equal(joint.getDist(), 5);
		assertRoundTrip(joint, () => joint.getAnchorA(), value => joint.setAnchorA(value), anchor);
		assertRoundTrip(joint, () => joint.getAnchorB(), value => joint.setAnchorB(value), anchor);
		assertRoundTrip(joint, () => joint.getDist(), value => joint.setDist(value), 7);
	});

	it('SlideJoint', () => {
		const joint = new SlideJoint(a, b, vzero, vzero, 1, 2);
		assert.equal(joint.getMin(), 1);
		assert.equal(joint.getMax(), 2);
		assertRoundTrip(joint, () => joint.getAnchorA(), value => joint.setAnchorA(value), anchor);
		assertRoundTrip(joint, () => joint.getAnchorB(), value => joint.setAnchorB(value), anchor);
		assertRoundTrip(joint, () => joint.getMin(), value => joint.setMin(value), 3);
		assertRoundTrip(joint, () => joint.getMax(), value => joint.setMax(value), 4);
	});

	it('PivotJoint', () => {
		const joint = new PivotJoint(a, b, v(1, 1), v(-1, -1));
		assert.deepEqual(joint.getAnchorA(), v(1, 1));
		assert.deepEqual(joint.getAnchorB(), v(-1, -1));
		assertRoundTrip(joint, () => joint.getAnchorA(), value => joint.setAnchorA(value), anchor);
		assertRoundTrip(joint, () => joint.getAnchorB(), value => joint.setAnchorB(value), anchor);
	});

	it('GrooveJoint', () => {
		const joint = new GrooveJoint(a, b, v(0, 0), v(2, 0), vzero);
		assert.deepEqual(joint.grvN, vperp(vnormalize(v(2, 0))));
		assertRoundTrip(joint, () => joint.getGrooveA(), value => joint.setGrooveA(value), v(-1, -1));
		assert.deepEqual(joint.grvN, vperp(vnormalize(vsub(v(2, 0), v(-1, -1)))));
		assertRoundTrip(joint, () => joint.getGrooveB(), value => joint.setGrooveB(value), v(3, 3));
		assert.deepEqual(joint.grvN, vperp(vnormalize(vsub(v(3, 3), v(-1, -1)))));
		assertRoundTrip(joint, () => joint.getAnchorB(), value => joint.setAnchorB(value), anchor);
	});

	it('DampedSpring', () => {
		const joint = new DampedSpring(a, b, vzero, vzero, 5, 10, 1);
		assert.equal(joint.getSpringForceFunc()(joint, 3), (5 - 3) * 10);
		assertRoundTrip(joint, () => joint.getAnchorA(), value => joint.setAnchorA(value), anchor);
		assertRoundTrip(joint, () => joint.getAnchorB(), value => joint.setAnchorB(value), anchor);
		assertRoundTrip(joint, () => joint.getRestLength(), value => joint.setRestLength(value), 6);
		assertRoundTrip(joint, () => joint.getStiffness(), value => joint.setStiffness(value), 20);
		assertRoundTrip(joint, () => joint.getDamping(), value => joint.setDamping(value), 2);
		assertRoundTrip(joint, () => joint.getSpringForceFunc(), value => joint.setSpringForceFunc(value), () => 1);
	});

	it('DampedRotarySpring', () => {
		const joint = new DampedRotarySpring(a, b, 0.5, 10, 1);
		assert.equal(joint.getSpringTorqueFunc()(joint, 2), (2 - 0.5) * 10);
		assertRoundTrip(joint, () => joint.getRestAngle(), value => joint.setRestAngle(value), 1.5);
		assertRoundTrip(joint, () => joint.getStiffness(), value => joint.setStiffness(value), 20);
		assertRoundTrip(joint, () => joint.getDamping(), value => joint.setDamping(value), 2);
		assertRoundTrip(joint, () => joint.getSpringTorqueFunc(), value => joint.setSpringTorqueFunc(value), () => 1);
	});

	it('RotaryLimitJoint', () => {
		const joint = new RotaryLimitJoint(a, b, -1, 1);
		assert.equal(joint.getMin(), -1);
		assert.equal(joint.getMax(), 1);
		assertRoundTrip(joint, () => joint.getMin(), value => joint.setMin(value), -2);
		assertRoundTrip(joint, () => joint.getMax(), value => joint.setMax(value), 2);
	});

	it('RatchetJoint', () => {
		b.setAngle(0.75);
		const joint = new RatchetJoint(a, b, 0.1, 0.5);
		b.setAngle(0);
		assert.equal(joint.getAngle(), 0.75);
		assert.equal(joint.getPhase(), 0.1);
		assert.equal(joint.getRatchet(), 0.5);
		assertRoundTrip(joint, () => joint.getAngle(), value => joint.setAngle(value), 1.25);
		assertRoundTrip(joint, () => joint.getPhase(), value => joint.setPhase(value), 0.2);
		assertRoundTrip(joint, () => joint.getRatchet(), value => joint.setRatchet(value), 0.25);
	});

	it('GearJoint', () => {
		const joint = new GearJoint(a, b, 0.5, 2);
		assert.equal(joint.ratioInv, 0.5);
		assertRoundTrip(joint, () => joint.getPhase(), value => joint.setPhase(value), 1);
		assertRoundTrip(joint, () => joint.getRatio(), value => joint.setRatio(value), 4);
		assert.equal(joint.ratioInv, 0.25);
	});

	it('SimpleMotor', () => {
		const joint = new SimpleMotor(a, b, 2);
		assert.equal(joint.getRate(), 2);
		assertRoundTrip(joint, () => joint.getRate(), value => joint.setRate(value), -3);
	});
});
