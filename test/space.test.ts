import assert from 'node:assert/strict';
import { describe, test } from 'node:test';
import {
	Body, BodyType, CircleShape, PinJoint, PolyShape, SHAPE_FILTER_ALL, SegmentShape, type Shape, Space, SpaceDebugDrawFlags,
	type SpaceDebugDrawOptions, bbNew, momentForCircle, shapeFilterNew, v, vzero,
} from '../src/index.js';

const DT = 1 / 60;

function makeSpace(): { space: Space; ground: Shape } {
	const space = new Space();
	space.setGravity(v(0, -100));
	const ground = space.addShape(new SegmentShape(space.getStaticBody(), v(-500, 0), v(500, 0), 0));
	ground.setFriction(1);
	return { space, ground };
}

function addBall(space: Space, x: number, y: number, radius = 10): { body: Body; shape: CircleShape } {
	const body = space.addBody(new Body(1, momentForCircle(1, 0, radius, vzero)));
	body.setPosition(v(x, y));
	const shape = space.addShape(new CircleShape(body, radius, vzero));
	shape.setFriction(0.7);
	return { body, shape };
}

function steps(space: Space, count: number): void {
	for (let i = 0; i < count; i++) space.step(DT);
}

describe('collision response', () => {
	test('a ball comes to rest on the ground', () => {
		const { space } = makeSpace();
		const { body } = addBall(space, 0, 50);
		steps(space, 300);

		assert.ok(Math.abs(body.getPosition().y - 10) < 0.2, `y = ${body.getPosition().y}`);
		assert.ok(Math.abs(body.getVelocity().y) < 1e-6);
	});

	test('sensors report collisions without a response', () => {
		const { space, ground } = makeSpace();
		ground.setSensor(true);
		ground.setCollisionType(1);
		const { body, shape } = addBall(space, 0, 15);
		shape.setCollisionType(2);

		let begins = 0;
		space.addCollisionHandler(1, 2).beginFunc = () => { begins++; return true; };
		steps(space, 60);

		assert.equal(begins, 1);
		assert.ok(body.getPosition().y < 0, 'the ball falls through the sensor');
	});

	test('ignoring a collision in begin lets shapes pass until they separate', () => {
		const { space, ground } = makeSpace();
		ground.setCollisionType(1);
		const { body, shape } = addBall(space, 0, 15);
		shape.setCollisionType(2);

		let separates = 0;
		const handler = space.addCollisionHandler(2, 1);
		handler.beginFunc = arb => arb.ignore();
		handler.separateFunc = () => { separates++; };
		steps(space, 60);

		assert.ok(body.getPosition().y < -20);
		assert.equal(separates, 1);
	});

	test('handler shapes arrive in the order the types were registered', () => {
		const { space, ground } = makeSpace();
		ground.setCollisionType(1);
		const { shape } = addBall(space, 0, 9);
		shape.setCollisionType(2);

		const orders: [Shape, Shape][] = [];
		space.addCollisionHandler(2, 1).preSolveFunc = arb => {
			orders.push(arb.getShapes());
			return true;
		};
		space.step(DT);

		assert.deepEqual(orders, [[shape, ground]]);
	});

	test('removing a shape calls separate with isRemoval() set', () => {
		const { space, ground } = makeSpace();
		const { shape } = addBall(space, 0, 9);

		const removals: boolean[] = [];
		space.addDefaultCollisionHandler().separateFunc = arb => { removals.push(arb.isRemoval()); };
		steps(space, 2);

		space.removeShape(shape);
		assert.deepEqual(removals, [true]);
		assert.equal(space.containsShape(shape), false);
		assert.equal(space.containsShape(ground), true);
	});

	test('constraints with collideBodies disabled keep their bodies from colliding', () => {
		const space = new Space();
		const a = addBall(space, 0, 0).body;
		const b = addBall(space, 5, 0).body;
		const joint = space.addConstraint(new PinJoint(a, b, vzero, vzero));
		joint.setCollideBodies(false);

		let collisions = 0;
		space.addDefaultCollisionHandler().beginFunc = () => { collisions++; return true; };
		steps(space, 5);
		assert.equal(collisions, 0);

		joint.setCollideBodies(true);
		steps(space, 1);
		assert.equal(collisions, 1);
	});

	test('filters with the same group or a failing mask do not collide', () => {
		const space = new Space();
		const a = addBall(space, 0, 0).shape;
		const b = addBall(space, 5, 0).shape;
		a.setFilter(shapeFilterNew(7, 1, 1));
		b.setFilter(shapeFilterNew(7, 1, 1));

		let collisions = 0;
		space.addDefaultCollisionHandler().beginFunc = () => { collisions++; return true; };
		space.step(DT);
		assert.equal(collisions, 0);

		b.setFilter(shapeFilterNew(0, 2, 1));
		space.step(DT);
		assert.equal(collisions, 0);

		b.setFilter(shapeFilterNew(0, 1, 1));
		space.step(DT);
		assert.equal(collisions, 1);
	});
});

describe('locking and post-step callbacks', () => {
	test('removing a shape during a step throws; a post-step callback does it safely', () => {
		const { space, ground } = makeSpace();
		ground.setCollisionType(1);
		const { shape } = addBall(space, 0, 9);
		shape.setCollisionType(2);

		const handler = space.addCollisionHandler(1, 2);
		handler.beginFunc = (arb, s) => {
			assert.throws(() => s.removeShape(shape), /cannot be done safely/);
			const [, ball] = arb.getShapes();
			assert.equal(s.addPostStepCallback(() => s.removeShape(ball), ball, null), true);
			assert.equal(s.addPostStepCallback(() => assert.fail('called twice'), ball, null), false);
			return true;
		};
		space.step(DT);

		assert.equal(space.containsShape(shape), false);
		assert.equal(space.isLocked(), false);
	});

	test('shapes need their body in the space first', () => {
		const space = new Space();
		const body = new Body(1, 1);
		assert.throws(() => space.addShape(new CircleShape(body, 1, vzero)), /must be added to the space before the shape/);
		assert.throws(() => space.removeBody(space.getStaticBody()), /designated static body/);
	});
});

describe('sleeping', () => {
	test('resting bodies fall asleep and wake when touched or gravity changes', () => {
		const { space } = makeSpace();
		space.setSleepTimeThreshold(0.5);
		const { body } = addBall(space, 0, 10.5);

		steps(space, 120);
		assert.equal(body.isSleeping(), true);

		let visited = 0;
		space.eachBody(() => { visited++; });
		assert.equal(visited, 1, 'eachBody includes sleeping bodies');

		space.setGravity(v(0, -50));
		assert.equal(body.isSleeping(), false);

		steps(space, 120);
		assert.equal(body.isSleeping(), true);

		body.applyImpulseAtWorldPoint(v(10, 0), body.getPosition());
		assert.equal(body.isSleeping(), false);
	});

	test('setGravity() wakes every separate sleeping group', () => {
		const { space } = makeSpace();
		space.setSleepTimeThreshold(0.5);
		const bodies = [-300, -100, 100, 300].map(x => addBall(space, x, 10.5).body);

		steps(space, 120);
		assert.deepEqual(bodies.map(body => body.isSleeping()), [true, true, true, true]);

		space.setGravity(v(0, -50));
		assert.deepEqual(bodies.map(body => body.isSleeping()), [false, false, false, false]);
	});

	test('sleep() and sleepWithGroup() put bodies to sleep immediately', () => {
		const space = new Space();
		space.setSleepTimeThreshold(1);
		const a = addBall(space, 0, 0).body;
		const b = addBall(space, 100, 0).body;

		a.sleep();
		b.sleepWithGroup(a);
		assert.equal(a.isSleeping(), true);
		assert.equal(b.isSleeping(), true);

		b.activate();
		assert.equal(a.isSleeping(), false, 'bodies in a group wake together');
	});
});

describe('queries', () => {
	test('nearest point and first segment queries return null when nothing is in range', () => {
		const { space } = makeSpace();
		addBall(space, 0, 100);

		assert.equal(space.pointQueryNearest(v(300, 300), 10, SHAPE_FILTER_ALL), null);
		assert.equal(space.segmentQueryFirst(v(300, 300), v(300, 200), 0, SHAPE_FILTER_ALL), null);

		const hit = space.segmentQueryFirst(v(0, 300), v(0, -10), 0, SHAPE_FILTER_ALL);
		assert.ok(hit);
		assert.ok(Math.abs(hit.point.y - 110) < 1e-9);
	});

	test('a segment query starting inside a shape hits at its start point', () => {
		const { space } = makeSpace();
		const { shape } = addBall(space, 0, 100);

		const hit = shape.segmentQuery(v(2, 101), v(50, 101), 0);
		assert.ok(hit);
		assert.equal(hit.alpha, 0);
		assert.deepEqual(hit.point, v(2, 101));

		const first = space.segmentQueryFirst(v(2, 101), v(50, 101), 0, SHAPE_FILTER_ALL);
		assert.equal(first?.shape, shape);
		assert.deepEqual(first?.point, v(2, 101));
	});

	// reindexStatic() only refreshes the static tree; like the C library it doesn't pair a moved
	// static shape with dynamic shapes that aren't moving. reindexShape() does.
	test('a reindexed static shape collides at its new position', () => {
		const space = new Space();
		const wallBody = space.addBody(Body.newStatic());
		const wall = space.addShape(PolyShape.box(wallBody, 10, 10, 0));
		addBall(space, 100, 0);

		let touching = false;
		space.addDefaultCollisionHandler().beginFunc = () => { touching = true; return true; };
		space.step(DT);
		assert.equal(touching, false);

		wallBody.setPosition(v(100, 0));
		space.reindexShapesForBody(wallBody);
		assert.equal(wall.getBB().l, 95);

		space.step(DT);
		assert.equal(touching, true);
	});

	test('the spatial hash finds the same collisions as the tree', () => {
		const run = (useHash: boolean): number[] => {
			const { space } = makeSpace();
			if (useHash) space.useSpatialHash(25, 500);
			// Spaced apart so each ball only touches the ground and pair order can't matter.
			const bodies = [0, 1, 2, 3, 4].map(i => addBall(space, i * 30, 20 + i * 25).body);
			steps(space, 120);
			return bodies.map(body => body.getPosition().y);
		};

		const tree = run(false);
		const hash = run(true);
		assert.deepEqual(hash, tree);
	});
});

describe('bodies and shapes', () => {
	test('changing a body to static moves it out of the simulation', () => {
		const { space } = makeSpace();
		const { body } = addBall(space, 0, 100);
		steps(space, 10);

		body.setType(BodyType.Static);
		const y = body.getPosition().y;
		steps(space, 10);
		assert.equal(body.getPosition().y, y);
		assert.equal(body.getVelocity().y, 0);

		// Dynamic again: mass is recomputed from the shapes, which have none here.
		body.setType(BodyType.Dynamic);
		assert.equal(body.getMass(), 0);
	});

	test('shape mass properties feed the body', () => {
		const space = new Space();
		const body = space.addBody(new Body(0, 0));
		const circle = space.addShape(new CircleShape(body, 2, v(1, 0)));
		circle.setMass(3);

		assert.equal(body.getMass(), 3);
		assert.ok(Math.abs(body.getMoment() - 3 * 2) < 1e-12);
		assert.deepEqual(body.getCenterOfGravity(), v(1, 0));

		circle.setRadius(4);
		assert.ok(Math.abs(body.getMoment() - 3 * 8) < 1e-12);
	});

	test('debugDraw draws each shape, constraint and contact point', () => {
		const { space } = makeSpace();
		const a = addBall(space, 0, 9).body;
		const box = space.addBody(new Body(1, 1));
		box.setPosition(v(40, 20));
		space.addShape(PolyShape.box2(box, bbNew(-5, -5, 5, 5), 0));
		space.addConstraint(new PinJoint(a, box, vzero, vzero));
		space.step(DT);

		const calls = { circle: 0, segment: 0, fatSegment: 0, polygon: 0, dot: 0 };
		const color = { r: 1, g: 1, b: 1, a: 1 };
		const options: SpaceDebugDrawOptions = {
			drawCircle: () => { calls.circle++; },
			drawSegment: () => { calls.segment++; },
			drawFatSegment: () => { calls.fatSegment++; },
			drawPolygon: verts => { calls.polygon++; assert.equal(verts.length, 4); },
			drawDot: () => { calls.dot++; },
			flags: SpaceDebugDrawFlags.Shapes | SpaceDebugDrawFlags.Constraints | SpaceDebugDrawFlags.CollisionPoints,
			shapeOutlineColor: color,
			colorForShape: () => color,
			constraintColor: color,
			collisionPointColor: color,
		};
		space.debugDraw(options);

		// One contact point between the ball and the ground, plus the pin joint's segment.
		assert.deepEqual(calls, { circle: 1, segment: 2, fatSegment: 1, polygon: 1, dot: 2 });
	});
});
