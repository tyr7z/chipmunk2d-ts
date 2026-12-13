// The scenes of harness.c, run against the port. Each scene appends lines in the same format
// the C harness prints, so the outputs can be compared line by line.
import {
	type Arbiter, Body, CircleShape, type Constraint, type ContactPointSet, DampedRotarySpring, DampedSpring, GearJoint,
	GrooveJoint, PinJoint, PivotJoint, PolyShape, PolylineSet, RatchetJoint, RotaryLimitJoint, SHAPE_FILTER_ALL, SegmentShape,
	type Shape, SimpleMotor, SlideJoint, Space, type Vect, areaForCircle, areaForPoly, areaForSegment, bbNew, bbSegmentQuery,
	bbWrapVect, centroidForPoly, convexHull, marchHard, marchSoft, momentForBox, momentForBox2, momentForCircle, momentForPoly,
	momentForSegment, polylineConvexDecomposition, polylineSimplifyCurves, polylineSimplifyVertexes, polylineToConvexHull,
	shapesCollide, transformBB, transformIdentity, transformInverse, transformMult, transformPoint, transformRigid,
	transformRotate, transformScale, transformWrap, v, vadd, vdist, vforangle, vmult, vslerp, vslerpconst, vzero,
} from '../../src/index.js';

type Token = string | number;

class Output {
	lines: Token[][] = [];

	line(...tokens: (Token | Vect | boolean)[]): void {
		const flat: Token[] = [];
		for (const token of tokens) {
			if (typeof token === 'boolean') flat.push(token ? 1 : 0);
			else if (typeof token === 'object') flat.push(token.x, token.y);
			else flat.push(token);
		}
		this.lines.push(flat);
	}
}

let bodies: Body[] = [];

function track(body: Body): Body {
	bodies.push(body);
	return body;
}

function dumpBodies(out: Output, scene: string, step: number): void {
	bodies.forEach((body, i) => {
		out.line(scene, 'step', step, 'body', i, body.getPosition(), body.getAngle(), body.getVelocity(), body.getAngularVelocity(), body.isSleeping());
	});
}

function run(out: Output, space: Space, scene: string, steps: number, every: number): void {
	for (let i = 1; i <= steps; i++) {
		space.step(1 / 60);
		if (i % every === 0) dumpBodies(out, scene, i);
	}
}

function addWalls(space: Space): Shape {
	const staticBody = space.getStaticBody();
	const ground = space.addShape(new SegmentShape(staticBody, v(-320, -240), v(320, -240), 0));
	ground.setElasticity(1);
	ground.setFriction(1);

	const left = space.addShape(new SegmentShape(staticBody, v(-320, -240), v(-320, 240), 0));
	left.setElasticity(1);
	left.setFriction(1);

	const right = space.addShape(new SegmentShape(staticBody, v(320, -240), v(320, 240), 0));
	right.setElasticity(1);
	right.setFriction(1);

	return ground;
}

function scenePyramid(out: Output, scene: string, useHash: boolean): void {
	bodies = [];
	const space = new Space();
	space.setIterations(10);
	space.setGravity(v(0, -100));
	if (useHash) space.useSpatialHash(20, 999);
	addWalls(space);

	for (let i = 0; i < 8; i++) {
		for (let j = 0; j <= i; j++) {
			const body = track(space.addBody(new Body(1, momentForBox(1, 30, 30))));
			body.setPosition(v(j * 32 - i * 16, 100 - i * 32));
			const shape = space.addShape(PolyShape.box(body, 30, 30, 0.5));
			shape.setElasticity(0);
			shape.setFriction(0.8);
		}
	}

	const ball = track(space.addBody(new Body(10, momentForCircle(10, 0, 15, vzero))));
	ball.setPosition(v(-200, 0));
	ball.setVelocity(v(150, 0));
	const ballShape = space.addShape(new CircleShape(ball, 15, vzero));
	ballShape.setElasticity(0.5);
	ballShape.setFriction(0.9);

	const pentagon: Vect[] = [];
	for (let i = 0; i < 5; i++) pentagon.push(vmult(vforangle(-2 * Math.PI * i / 5), 20));
	const poly = track(space.addBody(new Body(2, momentForPoly(2, pentagon, vzero, 1))));
	poly.setPosition(v(150, 50));
	poly.setAngularVelocity(-3);
	const polyShape = space.addShape(new PolyShape(poly, pentagon, transformRotate(0.3), 1));
	polyShape.setFriction(0.7);

	const rod = track(space.addBody(new Body(3, momentForSegment(3, v(-25, 0), v(25, 0), 5))));
	rod.setPosition(v(230, 0));
	rod.setAngle(0.5);
	const rodShape = space.addShape(new SegmentShape(rod, v(-25, 0), v(25, 0), 5));
	rodShape.setFriction(0.6);

	const pebble = track(space.addBody(new Body(1, momentForCircle(1, 0, 6, v(2, 0)))));
	pebble.setPosition(v(-160, 60));
	const pebbleShape = space.addShape(new CircleShape(pebble, 6, v(2, 0)));
	pebbleShape.setElasticity(0.8);
	pebbleShape.setFriction(0.4);

	run(out, space, scene, 600, 60);
}

function addJointBody(space: Space, pos: Vect): Body {
	const body = track(space.addBody(new Body(1, momentForCircle(1, 0, 15, vzero))));
	body.setPosition(pos);
	return body;
}

function sceneJoints(out: Output): void {
	bodies = [];
	const space = new Space();
	space.setIterations(10);
	space.setGravity(v(0, -100));
	space.setDamping(0.9);
	const staticBody = space.getStaticBody();

	for (let row = 0; row < 10; row++) {
		const pa = v(-200 + 40 * row, 200 - 10 * row);
		const pb = vadd(pa, v(60, 0));
		const a = addJointBody(space, pa);
		const b = addJointBody(space, pb);
		b.setVelocity(v(20, 40));
		b.setAngularVelocity(2);
		space.addConstraint(PivotJoint.fromPivot(staticBody, a, pa));

		const joint: Constraint = [
			() => new PinJoint(a, b, v(15, 0), v(-15, 0)),
			() => new SlideJoint(a, b, v(15, 0), v(-15, 0), 20, 40),
			() => new PivotJoint(a, b, v(30, 0), v(-30, 0)),
			() => new GrooveJoint(a, b, v(30, 10), v(30, -10), v(-30, 0)),
			() => new DampedSpring(a, b, v(15, 0), v(-15, 0), 20, 5, 0.3),
			() => new DampedRotarySpring(a, b, 0, 3000, 60),
			() => new RotaryLimitJoint(a, b, -Math.PI / 2, Math.PI / 2),
			() => new RatchetJoint(a, b, 0, Math.PI / 2),
			() => new GearJoint(a, b, 0, 2),
			() => new SimpleMotor(a, b, Math.PI),
		][row]();
		space.addConstraint(joint);

		if (row >= 5) space.addConstraint(new PivotJoint(a, b, v(30, 0), v(-30, 0)));
		if (row === 1) joint.setMaxForce(500);
		if (row === 2) joint.setErrorBias(0.5);
		if (row === 9) joint.setMaxForce(50000);
	}

	run(out, space, 'joints', 600, 60);
}

function sceneSleep(out: Output): void {
	bodies = [];
	const space = new Space();
	space.setIterations(15);
	space.setGravity(v(0, -100));
	space.setSleepTimeThreshold(0.5);
	addWalls(space);

	for (let i = 0; i < 10; i++) {
		const body = track(space.addBody(new Body(1, momentForBox(1, 40, 20))));
		body.setPosition(v(-100 + (i % 3) * 4, -225 + i * 21));
		const shape = space.addShape(PolyShape.box(body, 40, 20, 0));
		shape.setFriction(0.9);
	}

	run(out, space, 'sleep', 300, 30);

	bodies[9].applyImpulseAtWorldPoint(v(300, 0), bodies[9].localToWorld(v(0, 10)));
	run(out, space, 'sleep-wake', 120, 30);

	const paddle = track(space.addBody(Body.newKinematic()));
	paddle.setPosition(v(-250, -200));
	paddle.setVelocity(v(80, 0));
	space.addShape(PolyShape.box(paddle, 20, 60, 0));
	run(out, space, 'sleep-kinematic', 240, 30);
}

function queryIndex(shape: Shape | null): number {
	return shape ? (shape.getUserData() as number) : -1;
}

function contactPoints(set: ContactPointSet): (number | Vect)[] {
	return set.points.flatMap(point => [point.pointA, point.pointB, point.distance]);
}

function sceneCallbacks(out: Output): void {
	bodies = [];
	const space = new Space();
	space.setGravity(v(0, -100));
	const ground = addWalls(space);
	ground.setCollisionType(3);
	ground.setUserData(100);

	let beginCount = 0;
	let preSolveCount = 0;
	let postSolveCount = 0;
	let separateCount = 0;
	let wildcardBeginCount = 0;
	let sensorBeginCount = 0;
	let totalImpulse = vzero;
	let totalKE = 0;

	const handler = space.addCollisionHandler(1, 2);
	handler.beginFunc = () => { beginCount++; return true; };
	handler.preSolveFunc = () => { preSolveCount++; return true; };
	handler.postSolveFunc = (arb: Arbiter) => {
		postSolveCount++;
		totalImpulse = vadd(totalImpulse, arb.totalImpulse());
		totalKE += arb.totalKE();
	};
	handler.separateFunc = () => { separateCount++; };

	const wildcard = space.addWildcardHandler(3);
	wildcard.beginFunc = () => { wildcardBeginCount++; return true; };

	const sensorHandler = space.addCollisionHandler(4, 2);
	sensorHandler.beginFunc = () => { sensorBeginCount++; return false; };

	for (let i = 0; i < 6; i++) {
		const box = track(space.addBody(new Body(1, momentForBox(1, 20, 20))));
		box.setPosition(v(-100 + i * 40, -200 + (i % 2) * 30));
		const boxShape = space.addShape(PolyShape.box(box, 20, 20, 0));
		boxShape.setCollisionType(2);
		boxShape.setFriction(0.5);
		boxShape.setUserData(2 * i);

		const ball = track(space.addBody(new Body(1, momentForCircle(1, 0, 8, vzero))));
		ball.setPosition(v(-100 + i * 40 + (i - 3), -100 + i * 12));
		const ballShape = space.addShape(new CircleShape(ball, 8, vzero));
		ballShape.setCollisionType(1);
		ballShape.setElasticity(0.7);
		ballShape.setFriction(0.5);
		ballShape.setUserData(2 * i + 1);
	}

	const sensor = space.addShape(new SegmentShape(space.getStaticBody(), v(-200, -180), v(200, -180), 2));
	sensor.setSensor(true);
	sensor.setCollisionType(4);
	sensor.setUserData(101);

	run(out, space, 'callbacks', 240, 60);
	out.line('callbacks', 'counts', beginCount, preSolveCount, postSolveCount, separateCount, wildcardBeginCount, sensorBeginCount, totalImpulse, totalKE);

	const nearest = space.pointQueryNearest(v(-95, -150), 100, SHAPE_FILTER_ALL) ?? { shape: null, point: vzero, distance: 100, gradient: vzero };
	out.line('queries', 'nearest', queryIndex(nearest.shape), nearest.point, nearest.distance, nearest.gradient);

	const first = space.segmentQueryFirst(v(-15, 100), v(-15, -300), 1, SHAPE_FILTER_ALL) ?? { shape: null, point: v(-15, -300), normal: vzero, alpha: 1 };
	out.line('queries', 'first', queryIndex(first.shape), first.point, first.normal, first.alpha);

	space.pointQuery(v(0, -200), 40, SHAPE_FILTER_ALL, (shape, point, distance, gradient) => {
		out.line('queries', 'point', queryIndex(shape), point, distance, gradient);
	});
	space.segmentQuery(v(-300, -205), v(300, -215), 0, SHAPE_FILTER_ALL, (shape, point, normal, alpha) => {
		out.line('queries', 'segment', queryIndex(shape), point, normal, alpha);
	});
	space.bbQuery(bbNew(-60, -240, 60, -160), SHAPE_FILTER_ALL, shape => {
		out.line('queries', 'bb', queryIndex(shape));
	});

	const probeBody = Body.newKinematic();
	probeBody.setPosition(v(-20, -215));
	const probe = new CircleShape(probeBody, 30, vzero);
	const any = space.shapeQuery(probe, (shape, set) => {
		out.line('queries', 'shape', queryIndex(shape), set.points.length, set.normal, ...contactPoints(set));
	});
	out.line('queries', 'any', any);

	space.removeShape(ground);
	run(out, space, 'callbacks-removed', 120, 60);
	out.line('callbacks', 'counts-after-remove', beginCount, preSolveCount, postSolveCount, separateCount, wildcardBeginCount, sensorBeginCount);
}

function sceneSegments(out: Output): void {
	bodies = [];
	const space = new Space();
	space.setIterations(20);
	space.setGravity(v(0, -100));
	const staticBody = space.getStaticBody();

	const terrain: Vect[] = [];
	for (let i = 0; i < 9; i++) terrain.push(v(-320 + i * 80, -200 + ((i * 37) % 50)));
	for (let i = 0; i < 8; i++) {
		const seg = space.addShape(new SegmentShape(staticBody, terrain[i], terrain[i + 1], 2));
		seg.setNeighbors(terrain[i > 0 ? i - 1 : i], terrain[i < 7 ? i + 2 : i + 1]);
		seg.setFriction(1);
	}

	for (let i = 0; i < 5; i++) {
		const body = track(space.addBody(new Body(2, momentForSegment(2, v(-15, 0), v(15, 0), 4))));
		body.setPosition(v(-250 + i * 110, 50 + i * 20));
		body.setAngle(0.4 * i);
		const shape = space.addShape(new SegmentShape(body, v(-15, 0), v(15, 0), 4));
		shape.setFriction(0.3);

		const wheel = track(space.addBody(new Body(1, momentForCircle(1, 0, 10, vzero))));
		wheel.setPosition(v(-230 + i * 110, 120));
		wheel.setVelocity(v(30, 0));
		const wheelShape = space.addShape(new CircleShape(wheel, 10, vzero));
		wheelShape.setFriction(0.8);

		const tri = [v(-12, -8), v(12, -8), v(0, 14)];
		const wedge = track(space.addBody(new Body(1.5, momentForPoly(1.5, tri, vzero, 0))));
		wedge.setPosition(v(-270 + i * 110, 180));
		const wedgeShape = space.addShape(PolyShape.raw(wedge, tri, 0));
		wedgeShape.setFriction(0.5);
	}

	run(out, space, 'segments', 480, 60);
}

function sceneReindex(out: Output): void {
	for (let mode = 0; mode < 2; mode++) {
		bodies = [];
		const space = new Space();
		const wallBody = space.addBody(Body.newStatic());
		space.addShape(PolyShape.box(wallBody, 10, 10, 0));

		const ball = track(space.addBody(new Body(1, momentForCircle(1, 0, 10, vzero))));
		ball.setPosition(v(100, 0));
		space.addShape(new CircleShape(ball, 10, vzero));

		let begins = 0;
		space.addDefaultCollisionHandler().beginFunc = () => { begins++; return true; };
		space.step(1 / 60);

		wallBody.setPosition(v(95, 3));
		if (mode === 0) space.reindexStatic(); else space.reindexShapesForBody(wallBody);
		run(out, space, mode === 0 ? 'reindex-static' : 'reindex-shape', 30, 10);
		out.line('reindex', 'begins', mode, begins);
	}
}

function blobSample(point: Vect): number {
	const d1 = vdist(point, v(-3, 0));
	const d2 = vdist(point, v(4, 1));
	return 1.0 / (1.0 + d1 * d1 / 9.0) + 0.6 / (1.0 + d2 * d2 / 4.0);
}

function printLine(out: Output, label: string, line: readonly Vect[]): void {
	out.line('polyline', label, line.length, ...line);
}

function sceneGeometry(out: Output): void {
	const soft = new PolylineSet();
	marchSoft(bbNew(-10, -8, 10, 8), 41, 33, 0.5, (v0, v1) => soft.collectSegment(v0, v1), blobSample);
	for (const line of soft.lines) {
		printLine(out, 'soft', line);

		const curves = polylineSimplifyCurves(line, 0.2);
		printLine(out, 'curves', curves);

		printLine(out, 'vertexes', polylineSimplifyVertexes(line, 0.05));
		printLine(out, 'hull', polylineToConvexHull(line, 0.1));

		for (const part of polylineConvexDecomposition(curves, 0.3)) printLine(out, 'part', part);
	}

	const hard = new PolylineSet();
	marchHard(bbNew(-10, -8, 10, 8), 21, 17, 0.5, (v0, v1) => hard.collectSegment(v0, v1), blobSample);
	for (const line of hard.lines) printLine(out, 'hard', line);

	const cloud: Vect[] = [];
	for (let i = 0; i < 12; i++) cloud.push(v(((i * 7) % 11) - 5, ((i * 5) % 9) - 4));
	const { hull, first } = convexHull(cloud, 0);
	out.line('geometry', 'hull', hull.length, first, ...hull);

	const box = [v(-10, -5), v(10, -5), v(10, 5), v(-10, 5)];
	out.line(
		'geometry', 'moments',
		momentForCircle(2, 3, 7, v(1, 2)), areaForCircle(3, 7),
		momentForSegment(2, v(-3, 1), v(5, 2), 1.5), areaForSegment(v(-3, 1), v(5, 2), 1.5),
		momentForPoly(2, box, v(1, 1), 0), areaForPoly(box, 0.5), centroidForPoly(box),
		momentForBox(3, 4, 6), momentForBox2(3, bbNew(-1, -2, 3, 4)),
	);

	const bodyA = new Body(1, 1);
	bodyA.setPosition(v(1, 2));
	bodyA.setAngle(0.7);
	const bodyB = new Body(1, 1);
	bodyB.setPosition(v(12, 4));
	bodyB.setAngle(-0.4);

	const shapes: Shape[] = [
		new CircleShape(bodyA, 6, v(1, 0)),
		new SegmentShape(bodyA, v(-8, 0), v(8, 1), 2),
		PolyShape.box(bodyA, 12, 8, 1),
		new CircleShape(bodyB, 5, v(-1, 0)),
		new SegmentShape(bodyB, v(-6, -2), v(7, 2), 1),
		new PolyShape(bodyB, [v(-6, -4), v(6, -5), v(7, 3), v(0, 7), v(-5, 4)], transformIdentity, 0.5),
	];
	for (const shape of shapes) shape.cacheBB();

	for (let i = 0; i < 3; i++) {
		for (let j = 3; j < 6; j++) {
			const set = shapesCollide(shapes[i], shapes[j]);
			out.line('geometry', 'collide', i, j, set.points.length, set.normal, ...contactPoints(set));
		}
	}

	shapes.forEach((shape, i) => {
		const info = shape.pointQuery(v(6, 3));
		out.line('geometry', 'point', i, info.point, info.distance, info.gradient);

		const seg = shape.segmentQueryInfo(v(-20, 10), v(30, -6), 1.5);
		out.line('geometry', 'segment', i, seg.shape !== null, seg.point, seg.normal, seg.alpha);

		const bb = shape.getBB();
		out.line('geometry', 'bb', i, bb.l, bb.b, bb.r, bb.t, shape.getMoment(), shape.getArea(), shape.getCenterOfGravity());
	});

	const t = transformMult(transformRigid(v(3, -2), 0.6), transformScale(2, 0.5));
	const inv = transformInverse(t);
	const tbb = transformBB(t, bbNew(-1, -2, 3, 4));
	out.line(
		'geometry', 'transform',
		inv.a, inv.b, inv.c, inv.d, inv.tx, inv.ty,
		tbb.l, tbb.b, tbb.r, tbb.t,
		transformPoint(transformWrap(t, transformRotate(1.1)), v(2, 5)),
		vslerp(v(3, 1), v(-1, 4), 0.3), vslerpconst(v(3, 1), v(-1, 4), 0.5),
		bbWrapVect(bbNew(-5, -5, 5, 5), v(17, -12)), bbSegmentQuery(bbNew(-5, -5, 5, 5), v(-20, 1), v(20, 3)),
	);
}

/** Runs every reference scene and returns the output lines as token arrays. */
export function runScenes(): Token[][] {
	const out = new Output();
	scenePyramid(out, 'pyramid', false);
	scenePyramid(out, 'pyramid-hash', true);
	sceneJoints(out);
	sceneSleep(out);
	sceneCallbacks(out);
	sceneSegments(out);
	sceneReindex(out);
	sceneGeometry(out);
	return out.lines;
}
