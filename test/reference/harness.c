// Reference scenes run against the C library. test/reference/scenes.ts runs the same scenes
// against the port, and test/reference.test.ts compares the two outputs line by line.
// Regenerate expected.txt with test/reference/build.ps1.
#include <stdio.h>
#include <stdint.h>

#include "chipmunk/chipmunk.h"
#include "chipmunk/chipmunk_unsafe.h"
#include "chipmunk/cpPolyline.h"
#include "chipmunk/cpMarch.h"

#define PI 3.14159265358979323846
#define MAX_BODIES 128

static cpBody *bodies[MAX_BODIES];
static int bodyCount = 0;

static void p(double x) { printf(" %.17g", x); }
static void pv(cpVect v) { p(v.x); p(v.y); }

static cpBody *track(cpBody *body)
{
	bodies[bodyCount++] = body;
	return body;
}

static void dumpBodies(const char *scene, int step)
{
	for(int i = 0; i < bodyCount; i++){
		cpBody *body = bodies[i];
		printf("%s step %d body %d", scene, step, i);
		pv(cpBodyGetPosition(body)); p(cpBodyGetAngle(body));
		pv(cpBodyGetVelocity(body)); p(cpBodyGetAngularVelocity(body));
		printf(" %d\n", cpBodyIsSleeping(body) ? 1 : 0);
	}
}

static void run(cpSpace *space, const char *scene, int steps, int every)
{
	for(int i = 1; i <= steps; i++){
		cpSpaceStep(space, 1.0/60.0);
		if(i % every == 0) dumpBodies(scene, i);
	}
}

static cpShape *addWalls(cpSpace *space)
{
	cpBody *staticBody = cpSpaceGetStaticBody(space);
	cpShape *ground = cpSpaceAddShape(space, cpSegmentShapeNew(staticBody, cpv(-320, -240), cpv(320, -240), 0));
	cpShapeSetElasticity(ground, 1);
	cpShapeSetFriction(ground, 1);

	cpShape *left = cpSpaceAddShape(space, cpSegmentShapeNew(staticBody, cpv(-320, -240), cpv(-320, 240), 0));
	cpShapeSetElasticity(left, 1);
	cpShapeSetFriction(left, 1);

	cpShape *right = cpSpaceAddShape(space, cpSegmentShapeNew(staticBody, cpv(320, -240), cpv(320, 240), 0));
	cpShapeSetElasticity(right, 1);
	cpShapeSetFriction(right, 1);

	return ground;
}

static void scenePyramid(const char *scene, int useHash)
{
	bodyCount = 0;
	cpSpace *space = cpSpaceNew();
	cpSpaceSetIterations(space, 10);
	cpSpaceSetGravity(space, cpv(0, -100));
	if(useHash) cpSpaceUseSpatialHash(space, 20.0, 999);
	addWalls(space);

	for(int i = 0; i < 8; i++){
		for(int j = 0; j <= i; j++){
			cpBody *body = track(cpSpaceAddBody(space, cpBodyNew(1, cpMomentForBox(1, 30, 30))));
			cpBodySetPosition(body, cpv(j*32 - i*16, 100 - i*32));
			cpShape *shape = cpSpaceAddShape(space, cpBoxShapeNew(body, 30, 30, 0.5));
			cpShapeSetElasticity(shape, 0);
			cpShapeSetFriction(shape, 0.8);
		}
	}

	cpBody *ball = track(cpSpaceAddBody(space, cpBodyNew(10, cpMomentForCircle(10, 0, 15, cpvzero))));
	cpBodySetPosition(ball, cpv(-200, 0));
	cpBodySetVelocity(ball, cpv(150, 0));
	cpShape *ballShape = cpSpaceAddShape(space, cpCircleShapeNew(ball, 15, cpvzero));
	cpShapeSetElasticity(ballShape, 0.5);
	cpShapeSetFriction(ballShape, 0.9);

	cpVect pentagon[5];
	for(int i = 0; i < 5; i++) pentagon[i] = cpvmult(cpvforangle(-2*PI*i/5), 20);
	cpBody *poly = track(cpSpaceAddBody(space, cpBodyNew(2, cpMomentForPoly(2, 5, pentagon, cpvzero, 1))));
	cpBodySetPosition(poly, cpv(150, 50));
	cpBodySetAngularVelocity(poly, -3);
	cpShape *polyShape = cpSpaceAddShape(space, cpPolyShapeNew(poly, 5, pentagon, cpTransformRotate(0.3), 1));
	cpShapeSetFriction(polyShape, 0.7);

	cpBody *rod = track(cpSpaceAddBody(space, cpBodyNew(3, cpMomentForSegment(3, cpv(-25, 0), cpv(25, 0), 5))));
	cpBodySetPosition(rod, cpv(230, 0));
	cpBodySetAngle(rod, 0.5);
	cpShape *rodShape = cpSpaceAddShape(space, cpSegmentShapeNew(rod, cpv(-25, 0), cpv(25, 0), 5));
	cpShapeSetFriction(rodShape, 0.6);

	cpBody *pebble = track(cpSpaceAddBody(space, cpBodyNew(1, cpMomentForCircle(1, 0, 6, cpv(2, 0)))));
	cpBodySetPosition(pebble, cpv(-160, 60));
	cpShape *pebbleShape = cpSpaceAddShape(space, cpCircleShapeNew(pebble, 6, cpv(2, 0)));
	cpShapeSetElasticity(pebbleShape, 0.8);
	cpShapeSetFriction(pebbleShape, 0.4);

	run(space, scene, 600, 60);
}

static cpBody *addJointBody(cpSpace *space, cpVect pos)
{
	cpBody *body = track(cpSpaceAddBody(space, cpBodyNew(1, cpMomentForCircle(1, 0, 15, cpvzero))));
	cpBodySetPosition(body, pos);
	return body;
}

static void sceneJoints(void)
{
	bodyCount = 0;
	cpSpace *space = cpSpaceNew();
	cpSpaceSetIterations(space, 10);
	cpSpaceSetGravity(space, cpv(0, -100));
	cpSpaceSetDamping(space, 0.9);
	cpBody *staticBody = cpSpaceGetStaticBody(space);

	for(int row = 0; row < 10; row++){
		cpVect pa = cpv(-200 + 40*row, 200 - 10*row);
		cpVect pb = cpvadd(pa, cpv(60, 0));
		cpBody *a = addJointBody(space, pa);
		cpBody *b = addJointBody(space, pb);
		cpBodySetVelocity(b, cpv(20, 40));
		cpBodySetAngularVelocity(b, 2);
		cpSpaceAddConstraint(space, cpPivotJointNew(staticBody, a, pa));

		cpConstraint *joint = NULL;
		switch(row){
			case 0: joint = cpPinJointNew(a, b, cpv(15, 0), cpv(-15, 0)); break;
			case 1: joint = cpSlideJointNew(a, b, cpv(15, 0), cpv(-15, 0), 20, 40); break;
			case 2: joint = cpPivotJointNew2(a, b, cpv(30, 0), cpv(-30, 0)); break;
			case 3: joint = cpGrooveJointNew(a, b, cpv(30, 10), cpv(30, -10), cpv(-30, 0)); break;
			case 4: joint = cpDampedSpringNew(a, b, cpv(15, 0), cpv(-15, 0), 20, 5, 0.3); break;
			case 5: joint = cpDampedRotarySpringNew(a, b, 0, 3000, 60); break;
			case 6: joint = cpRotaryLimitJointNew(a, b, -PI/2, PI/2); break;
			case 7: joint = cpRatchetJointNew(a, b, 0, PI/2); break;
			case 8: joint = cpGearJointNew(a, b, 0, 2); break;
			case 9: joint = cpSimpleMotorNew(a, b, PI); break;
		}
		cpSpaceAddConstraint(space, joint);

		// The rotary joints only constrain angles, so hang b from a as well.
		if(row >= 5) cpSpaceAddConstraint(space, cpPivotJointNew2(a, b, cpv(30, 0), cpv(-30, 0)));
		if(row == 1) cpConstraintSetMaxForce(joint, 500);
		if(row == 2) cpConstraintSetErrorBias(joint, 0.5);
		if(row == 9) cpConstraintSetMaxForce(joint, 50000);
	}

	run(space, "joints", 600, 60);
}

static void sceneSleep(void)
{
	bodyCount = 0;
	cpSpace *space = cpSpaceNew();
	cpSpaceSetIterations(space, 15);
	cpSpaceSetGravity(space, cpv(0, -100));
	cpSpaceSetSleepTimeThreshold(space, 0.5);
	addWalls(space);

	for(int i = 0; i < 10; i++){
		cpBody *body = track(cpSpaceAddBody(space, cpBodyNew(1, cpMomentForBox(1, 40, 20))));
		cpBodySetPosition(body, cpv(-100 + (i % 3)*4, -225 + i*21));
		cpShape *shape = cpSpaceAddShape(space, cpBoxShapeNew(body, 40, 20, 0));
		cpShapeSetFriction(shape, 0.9);
	}

	run(space, "sleep", 300, 30);

	cpBodyApplyImpulseAtWorldPoint(bodies[9], cpv(300, 0), cpBodyLocalToWorld(bodies[9], cpv(0, 10)));
	run(space, "sleep-wake", 120, 30);

	cpBody *paddle = track(cpSpaceAddBody(space, cpBodyNewKinematic()));
	cpBodySetPosition(paddle, cpv(-250, -200));
	cpBodySetVelocity(paddle, cpv(80, 0));
	cpSpaceAddShape(space, cpBoxShapeNew(paddle, 20, 60, 0));
	run(space, "sleep-kinematic", 240, 30);
}

static int beginCount, preSolveCount, postSolveCount, separateCount, wildcardBeginCount, sensorBeginCount;
static cpVect totalImpulse;
static double totalKE;

static cpBool begin(cpArbiter *arb, cpSpace *space, cpDataPointer data){ beginCount++; return cpTrue; }
static cpBool preSolve(cpArbiter *arb, cpSpace *space, cpDataPointer data){ preSolveCount++; return cpTrue; }
static void postSolve(cpArbiter *arb, cpSpace *space, cpDataPointer data)
{
	postSolveCount++;
	totalImpulse = cpvadd(totalImpulse, cpArbiterTotalImpulse(arb));
	totalKE += cpArbiterTotalKE(arb);
}
static void separate(cpArbiter *arb, cpSpace *space, cpDataPointer data){ separateCount++; }
static cpBool wildcardBegin(cpArbiter *arb, cpSpace *space, cpDataPointer data){ wildcardBeginCount++; return cpTrue; }
static cpBool sensorBegin(cpArbiter *arb, cpSpace *space, cpDataPointer data){ sensorBeginCount++; return cpFalse; }

static int queryIndex(const cpShape *shape)
{
	return shape ? (int)(intptr_t)cpShapeGetUserData(shape) : -1;
}

static void pointQueryFunc(cpShape *shape, cpVect point, cpFloat distance, cpVect gradient, void *data)
{
	printf("queries point %d", queryIndex(shape)); pv(point); p(distance); pv(gradient); printf("\n");
}

static void segmentQueryFunc(cpShape *shape, cpVect point, cpVect normal, cpFloat alpha, void *data)
{
	printf("queries segment %d", queryIndex(shape)); pv(point); pv(normal); p(alpha); printf("\n");
}

static void bbQueryFunc(cpShape *shape, void *data)
{
	printf("queries bb %d\n", queryIndex(shape));
}

static void shapeQueryFunc(cpShape *shape, cpContactPointSet *points, void *data)
{
	printf("queries shape %d %d", queryIndex(shape), points->count);
	pv(points->normal);
	for(int i = 0; i < points->count; i++){ pv(points->points[i].pointA); pv(points->points[i].pointB); p(points->points[i].distance); }
	printf("\n");
}

static void sceneCallbacks(void)
{
	bodyCount = 0;
	cpSpace *space = cpSpaceNew();
	cpSpaceSetGravity(space, cpv(0, -100));
	cpShape *ground = addWalls(space);
	cpShapeSetCollisionType(ground, 3);
	cpShapeSetUserData(ground, (void *)(intptr_t)100);

	cpCollisionHandler *handler = cpSpaceAddCollisionHandler(space, 1, 2);
	handler->beginFunc = begin;
	handler->preSolveFunc = preSolve;
	handler->postSolveFunc = postSolve;
	handler->separateFunc = separate;

	cpCollisionHandler *wildcard = cpSpaceAddWildcardHandler(space, 3);
	wildcard->beginFunc = wildcardBegin;

	cpCollisionHandler *sensorHandler = cpSpaceAddCollisionHandler(space, 4, 2);
	sensorHandler->beginFunc = sensorBegin;

	for(int i = 0; i < 6; i++){
		cpBody *box = track(cpSpaceAddBody(space, cpBodyNew(1, cpMomentForBox(1, 20, 20))));
		cpBodySetPosition(box, cpv(-100 + i*40, -200 + (i % 2)*30));
		cpShape *boxShape = cpSpaceAddShape(space, cpBoxShapeNew(box, 20, 20, 0));
		cpShapeSetCollisionType(boxShape, 2);
		cpShapeSetFriction(boxShape, 0.5);
		cpShapeSetUserData(boxShape, (void *)(intptr_t)(2*i));

		cpBody *ball = track(cpSpaceAddBody(space, cpBodyNew(1, cpMomentForCircle(1, 0, 8, cpvzero))));
		cpBodySetPosition(ball, cpv(-100 + i*40 + (i - 3), -100 + i*12));
		cpShape *ballShape = cpSpaceAddShape(space, cpCircleShapeNew(ball, 8, cpvzero));
		cpShapeSetCollisionType(ballShape, 1);
		cpShapeSetElasticity(ballShape, 0.7);
		cpShapeSetFriction(ballShape, 0.5);
		cpShapeSetUserData(ballShape, (void *)(intptr_t)(2*i + 1));
	}

	cpShape *sensor = cpSpaceAddShape(space, cpSegmentShapeNew(cpSpaceGetStaticBody(space), cpv(-200, -180), cpv(200, -180), 2));
	cpShapeSetSensor(sensor, cpTrue);
	cpShapeSetCollisionType(sensor, 4);
	cpShapeSetUserData(sensor, (void *)(intptr_t)101);

	run(space, "callbacks", 240, 60);
	printf("callbacks counts %d %d %d %d %d %d", beginCount, preSolveCount, postSolveCount, separateCount, wildcardBeginCount, sensorBeginCount);
	pv(totalImpulse); p(totalKE); printf("\n");

	cpPointQueryInfo nearest;
	cpShape *hit = cpSpacePointQueryNearest(space, cpv(-95, -150), 100, CP_SHAPE_FILTER_ALL, &nearest);
	printf("queries nearest %d", queryIndex(hit)); pv(nearest.point); p(nearest.distance); pv(nearest.gradient); printf("\n");

	cpSegmentQueryInfo first;
	hit = cpSpaceSegmentQueryFirst(space, cpv(-15, 100), cpv(-15, -300), 1, CP_SHAPE_FILTER_ALL, &first);
	printf("queries first %d", queryIndex(hit)); pv(first.point); pv(first.normal); p(first.alpha); printf("\n");

	cpSpacePointQuery(space, cpv(0, -200), 40, CP_SHAPE_FILTER_ALL, pointQueryFunc, NULL);
	cpSpaceSegmentQuery(space, cpv(-300, -205), cpv(300, -215), 0, CP_SHAPE_FILTER_ALL, segmentQueryFunc, NULL);
	cpSpaceBBQuery(space, cpBBNew(-60, -240, 60, -160), CP_SHAPE_FILTER_ALL, bbQueryFunc, NULL);

	cpBody *probeBody = cpBodyNewKinematic();
	cpBodySetPosition(probeBody, cpv(-20, -215));
	cpShape *probe = cpCircleShapeNew(probeBody, 30, cpvzero);
	cpBool any = cpSpaceShapeQuery(space, probe, shapeQueryFunc, NULL);
	printf("queries any %d\n", any ? 1 : 0);

	cpSpaceRemoveShape(space, ground);
	run(space, "callbacks-removed", 120, 60);
	printf("callbacks counts-after-remove %d %d %d %d %d %d\n", beginCount, preSolveCount, postSolveCount, separateCount, wildcardBeginCount, sensorBeginCount);
}

static void sceneSegments(void)
{
	bodyCount = 0;
	cpSpace *space = cpSpaceNew();
	cpSpaceSetIterations(space, 20);
	cpSpaceSetGravity(space, cpv(0, -100));
	cpBody *staticBody = cpSpaceGetStaticBody(space);

	// A bumpy terrain of segments with neighbors set so things slide over the joints.
	cpVect terrain[9];
	for(int i = 0; i < 9; i++) terrain[i] = cpv(-320 + i*80, -200 + ((i*37) % 50));
	for(int i = 0; i < 8; i++){
		cpShape *seg = cpSpaceAddShape(space, cpSegmentShapeNew(staticBody, terrain[i], terrain[i + 1], 2));
		cpSegmentShapeSetNeighbors(seg, terrain[i > 0 ? i - 1 : i], terrain[i < 7 ? i + 2 : i + 1]);
		cpShapeSetFriction(seg, 1);
	}

	for(int i = 0; i < 5; i++){
		cpBody *body = track(cpSpaceAddBody(space, cpBodyNew(2, cpMomentForSegment(2, cpv(-15, 0), cpv(15, 0), 4))));
		cpBodySetPosition(body, cpv(-250 + i*110, 50 + i*20));
		cpBodySetAngle(body, 0.4*i);
		cpShape *shape = cpSpaceAddShape(space, cpSegmentShapeNew(body, cpv(-15, 0), cpv(15, 0), 4));
		cpShapeSetFriction(shape, 0.3);

		cpBody *wheel = track(cpSpaceAddBody(space, cpBodyNew(1, cpMomentForCircle(1, 0, 10, cpvzero))));
		cpBodySetPosition(wheel, cpv(-230 + i*110, 120));
		cpBodySetVelocity(wheel, cpv(30, 0));
		cpShape *wheelShape = cpSpaceAddShape(space, cpCircleShapeNew(wheel, 10, cpvzero));
		cpShapeSetFriction(wheelShape, 0.8);

		cpVect tri[3] = {cpv(-12, -8), cpv(12, -8), cpv(0, 14)};
		cpBody *wedge = track(cpSpaceAddBody(space, cpBodyNew(1.5, cpMomentForPoly(1.5, 3, tri, cpvzero, 0))));
		cpBodySetPosition(wedge, cpv(-270 + i*110, 180));
		cpShape *wedgeShape = cpSpaceAddShape(space, cpPolyShapeNewRaw(wedge, 3, tri, 0));
		cpShapeSetFriction(wedgeShape, 0.5);
	}

	run(space, "segments", 480, 60);
}

static int reindexBegins;
static cpBool reindexBegin(cpArbiter *arb, cpSpace *space, cpDataPointer data){ reindexBegins++; return cpTrue; }

static void sceneReindex(void)
{
	for(int mode = 0; mode < 2; mode++){
		bodyCount = 0;
		cpSpace *space = cpSpaceNew();
		cpBody *wallBody = cpSpaceAddBody(space, cpBodyNewStatic());
		cpSpaceAddShape(space, cpBoxShapeNew(wallBody, 10, 10, 0));

		cpBody *ball = track(cpSpaceAddBody(space, cpBodyNew(1, cpMomentForCircle(1, 0, 10, cpvzero))));
		cpBodySetPosition(ball, cpv(100, 0));
		cpSpaceAddShape(space, cpCircleShapeNew(ball, 10, cpvzero));

		reindexBegins = 0;
		cpSpaceAddDefaultCollisionHandler(space)->beginFunc = reindexBegin;
		cpSpaceStep(space, 1.0/60.0);

		cpBodySetPosition(wallBody, cpv(95, 3));
		if(mode == 0) cpSpaceReindexStatic(space); else cpSpaceReindexShapesForBody(space, wallBody);
		run(space, mode == 0 ? "reindex-static" : "reindex-shape", 30, 10);
		printf("reindex begins %d %d\n", mode, reindexBegins);
	}
}

static cpFloat blobSample(cpVect point, void *data)
{
	cpFloat d1 = cpvdist(point, cpv(-3, 0));
	cpFloat d2 = cpvdist(point, cpv(4, 1));
	return 1.0/(1.0 + d1*d1/9.0) + 0.6/(1.0 + d2*d2/4.0);
}

static void printLine(const char *label, cpPolyline *line)
{
	printf("polyline %s %d", label, line->count);
	for(int i = 0; i < line->count; i++) pv(line->verts[i]);
	printf("\n");
}

static void sceneGeometry(void)
{
	cpPolylineSet *soft = cpPolylineSetNew();
	cpMarchSoft(cpBBNew(-10, -8, 10, 8), 41, 33, 0.5, (cpMarchSegmentFunc)cpPolylineSetCollectSegment, soft, blobSample, NULL);
	for(int i = 0; i < soft->count; i++){
		cpPolyline *line = soft->lines[i];
		printLine("soft", line);

		cpPolyline *curves = cpPolylineSimplifyCurves(line, 0.2);
		printLine("curves", curves);

		cpPolyline *vertexes = cpPolylineSimplifyVertexes(line, 0.05);
		printLine("vertexes", vertexes);

		cpPolyline *hull = cpPolylineToConvexHull(line, 0.1);
		printLine("hull", hull);

		cpPolylineSet *parts = cpPolylineConvexDecomposition(curves, 0.3);
		for(int j = 0; j < parts->count; j++) printLine("part", parts->lines[j]);
	}

	cpPolylineSet *hard = cpPolylineSetNew();
	cpMarchHard(cpBBNew(-10, -8, 10, 8), 21, 17, 0.5, (cpMarchSegmentFunc)cpPolylineSetCollectSegment, hard, blobSample, NULL);
	for(int i = 0; i < hard->count; i++) printLine("hard", hard->lines[i]);

	cpVect cloud[12];
	for(int i = 0; i < 12; i++) cloud[i] = cpv(((i*7) % 11) - 5, ((i*5) % 9) - 4);
	cpVect hullVerts[12];
	int first = -1;
	int hullCount = cpConvexHull(12, cloud, hullVerts, &first, 0.0);
	printf("geometry hull %d %d", hullCount, first);
	for(int i = 0; i < hullCount; i++) pv(hullVerts[i]);
	printf("\n");

	cpVect box[4] = {cpv(-10, -5), cpv(10, -5), cpv(10, 5), cpv(-10, 5)};
	printf("geometry moments");
	p(cpMomentForCircle(2, 3, 7, cpv(1, 2))); p(cpAreaForCircle(3, 7));
	p(cpMomentForSegment(2, cpv(-3, 1), cpv(5, 2), 1.5)); p(cpAreaForSegment(cpv(-3, 1), cpv(5, 2), 1.5));
	p(cpMomentForPoly(2, 4, box, cpv(1, 1), 0)); p(cpAreaForPoly(4, box, 0.5)); pv(cpCentroidForPoly(4, box));
	p(cpMomentForBox(3, 4, 6)); p(cpMomentForBox2(3, cpBBNew(-1, -2, 3, 4)));
	printf("\n");

	cpBody *bodyA = cpBodyNew(1, 1);
	cpBodySetPosition(bodyA, cpv(1, 2));
	cpBodySetAngle(bodyA, 0.7);
	cpBody *bodyB = cpBodyNew(1, 1);
	cpBodySetPosition(bodyB, cpv(12, 4));
	cpBodySetAngle(bodyB, -0.4);

	cpShape *shapes[6] = {
		cpCircleShapeNew(bodyA, 6, cpv(1, 0)),
		cpSegmentShapeNew(bodyA, cpv(-8, 0), cpv(8, 1), 2),
		cpBoxShapeNew(bodyA, 12, 8, 1),
		cpCircleShapeNew(bodyB, 5, cpv(-1, 0)),
		cpSegmentShapeNew(bodyB, cpv(-6, -2), cpv(7, 2), 1),
		cpPolyShapeNew(bodyB, 5, (cpVect[]){cpv(-6, -4), cpv(6, -5), cpv(7, 3), cpv(0, 7), cpv(-5, 4)}, cpTransformIdentity, 0.5),
	};
	for(int i = 0; i < 6; i++) cpShapeCacheBB(shapes[i]);

	for(int i = 0; i < 3; i++){
		for(int j = 3; j < 6; j++){
			cpContactPointSet set = cpShapesCollide(shapes[i], shapes[j]);
			printf("geometry collide %d %d %d", i, j, set.count);
			pv(set.normal);
			for(int k = 0; k < set.count; k++){ pv(set.points[k].pointA); pv(set.points[k].pointB); p(set.points[k].distance); }
			printf("\n");
		}
	}

	for(int i = 0; i < 6; i++){
		cpPointQueryInfo info;
		cpShapePointQuery(shapes[i], cpv(6, 3), &info);
		printf("geometry point %d", i); pv(info.point); p(info.distance); pv(info.gradient); printf("\n");

		cpSegmentQueryInfo seg;
		cpBool hit = cpShapeSegmentQuery(shapes[i], cpv(-20, 10), cpv(30, -6), 1.5, &seg);
		printf("geometry segment %d %d", i, hit ? 1 : 0); pv(seg.point); pv(seg.normal); p(seg.alpha); printf("\n");

		cpBB bb = cpShapeGetBB(shapes[i]);
		printf("geometry bb %d", i); p(bb.l); p(bb.b); p(bb.r); p(bb.t);
		p(cpShapeGetMoment(shapes[i])); p(cpShapeGetArea(shapes[i])); pv(cpShapeGetCenterOfGravity(shapes[i]));
		printf("\n");
	}

	cpTransform t = cpTransformMult(cpTransformRigid(cpv(3, -2), 0.6), cpTransformScale(2, 0.5));
	cpTransform inv = cpTransformInverse(t);
	cpBB tbb = cpTransformbBB(t, cpBBNew(-1, -2, 3, 4));
	printf("geometry transform");
	p(inv.a); p(inv.b); p(inv.c); p(inv.d); p(inv.tx); p(inv.ty);
	p(tbb.l); p(tbb.b); p(tbb.r); p(tbb.t);
	pv(cpTransformPoint(cpTransformWrap(t, cpTransformRotate(1.1)), cpv(2, 5)));
	pv(cpvslerp(cpv(3, 1), cpv(-1, 4), 0.3)); pv(cpvslerpconst(cpv(3, 1), cpv(-1, 4), 0.5));
	pv(cpBBWrapVect(cpBBNew(-5, -5, 5, 5), cpv(17, -12))); p(cpBBSegmentQuery(cpBBNew(-5, -5, 5, 5), cpv(-20, 1), cpv(20, 3)));
	printf("\n");
}

int main(void)
{
	scenePyramid("pyramid", 0);
	scenePyramid("pyramid-hash", 1);
	sceneJoints();
	sceneSleep();
	sceneCallbacks();
	sceneSegments();
	sceneReindex();
	sceneGeometry();
	return 0;
}
