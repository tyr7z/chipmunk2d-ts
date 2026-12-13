import {
	Arbiter, ArbiterState, type CollisionHandler, alwaysCollide, collisionHandlerDoNothing, doNothing,
} from './arbiter.js';
import { arrayDeleteObj } from './array.js';
import { type BB, bbIntersects, bbNewForCircle } from './bb.js';
import { BBTree } from './bbTree.js';
import { Body, BodyType, arbiterNext, constraintNext } from './body.js';
import { collide } from './collision.js';
import type { Constraint } from './constraint.js';
import { HashSet } from './hashSet.js';
import {
	type ContactPointSet, type PointQueryInfo, type SegmentQueryInfo, type Shape, type ShapeFilter, shapeFilterReject, shapesCollide,
} from './shape.js';
import { SpaceHash } from './spaceHash.js';
import { type SpaceDebugDrawOptions, spaceDebugDraw } from './spaceDebug.js';
import type { SpatialIndex, SpatialIndexQueryFunc } from './spatialIndex.js';
import {
	type CollisionID, type CollisionType, DEFAULT_ERROR_BIAS, type Timestamp, WILDCARD_COLLISION_TYPE, assertHard, assertSoft, assertWarn, fmax,
} from './types.js';
import { type Vect, vlengthsq, vzero } from './vect.js';

/** Post-step callback. key and data are the values passed to addPostStepCallback(). */
export type PostStepFunc = (space: Space, key: unknown, data: unknown) => void;

/** Nearest point query callback. */
export type SpacePointQueryFunc = (shape: Shape, point: Vect, distance: number, gradient: Vect) => void;
/** Segment query callback. */
export type SpaceSegmentQueryFunc = (shape: Shape, point: Vect, normal: Vect, alpha: number) => void;
/** Rectangle query callback. */
export type SpaceBBQueryFunc = (shape: Shape) => void;
/** Shape query callback. */
export type SpaceShapeQueryFunc = (shape: Shape, points: ContactPointSet) => void;

interface PostStepCallback {
	func: PostStepFunc | null;
	key: unknown;
	data: unknown;
}

function defaultBegin(arb: Arbiter, space: Space): boolean {
	const retA = arb.callWildcardBeginA(space);
	const retB = arb.callWildcardBeginB(space);
	return retA && retB;
}

function defaultPreSolve(arb: Arbiter, space: Space): boolean {
	const retA = arb.callWildcardPreSolveA(space);
	const retB = arb.callWildcardPreSolveB(space);
	return retA && retB;
}

function defaultPostSolve(arb: Arbiter, space: Space): void {
	arb.callWildcardPostSolveA(space);
	arb.callWildcardPostSolveB(space);
}

function defaultSeparate(arb: Arbiter, space: Space): void {
	arb.callWildcardSeparateA(space);
	arb.callWildcardSeparateB(space);
}

// Uses the wildcard type since the default handler should never match any type pair.
const collisionHandlerDefault: CollisionHandler = Object.freeze({
	typeA: WILDCARD_COLLISION_TYPE,
	typeB: WILDCARD_COLLISION_TYPE,
	beginFunc: defaultBegin,
	preSolveFunc: defaultPreSolve,
	postSolveFunc: defaultPostSolve,
	separateFunc: defaultSeparate,
	userData: null,
});

function bodyOf(shape: Shape): Body {
	const body = shape.body;
	assertSoft(body !== null, 'Internal Error: A shape in a space has no body.');
	return body;
}

function shapeGetBB(shape: Shape): BB {
	return shape.bb;
}

/** Velocity estimate the BBTree uses to fatten bounding boxes in the direction of motion. */
function shapeVelocityFunc(shape: Shape): Vect {
	return bodyOf(shape).v;
}

type ShapePair = readonly [Shape, Shape];

function arbiterSetEql(shapes: ShapePair, arb: Arbiter): boolean {
	const a = shapes[0];
	const b = shapes[1];
	return (a === arb.a && b === arb.b) || (b === arb.a && a === arb.b);
}

// Symmetric in its arguments like CP_HASH_PAIR. The C library hashes the shapes' addresses,
// which only affects the order separate callbacks fire in when several pairs separate at once.
function arbiterHash(a: Shape, b: Shape): number {
	return (Math.imul(a.hashid, 3344921057) ^ Math.imul(b.hashid, 3344921057)) >>> 0;
}

function queryRejectConstraint(a: Body, b: Body): boolean {
	for (let constraint = a.constraintList; constraint; constraint = constraintNext(constraint, a)) {
		if (
			!constraint.collideBodies && (
				(constraint.a === a && constraint.b === b) ||
				(constraint.a === b && constraint.b === a)
			)
		) return true;
	}

	return false;
}

function queryReject(a: Shape, b: Shape): boolean {
	return (
		// BBoxes must overlap.
		!bbIntersects(a.bb, b.bb) ||
		// Don't collide shapes attached to the same body.
		a.body === b.body ||
		// Don't collide shapes that are filtered.
		shapeFilterReject(a.filter, b.filter) ||
		// Don't collide bodies if they have a constraint with collideBodies === false.
		queryRejectConstraint(bodyOf(a), bodyOf(b))
	);
}

// A function rather than an inline comparison so TypeScript doesn't narrow away the state a
// callback may have changed in between.
function isIgnored(arb: Arbiter): boolean {
	return arb.state === ArbiterState.Ignore;
}

function componentRoot(body: Body | null): Body | null {
	return body ? body.sleeping.root : null;
}

function componentAdd(root: Body, body: Body): void {
	body.sleeping.root = root;

	if (body !== root) {
		body.sleeping.next = root.sleeping.next;
		root.sleeping.next = body;
	}
}

function floodFillComponent(root: Body, body: Body): void {
	// Kinematic bodies cannot be put to sleep and prevent bodies they are touching from sleeping.
	// Static bodies are effectively sleeping all the time.
	if (body.getType() !== BodyType.Dynamic) return;

	const otherRoot = componentRoot(body);
	if (otherRoot === null) {
		componentAdd(root, body);

		for (let arb = body.arbiterList; arb; arb = arbiterNext(arb, body)) {
			floodFillComponent(root, body === arb.bodyA ? arb.bodyB : arb.bodyA);
		}
		for (let constraint = body.constraintList; constraint; constraint = constraintNext(constraint, body)) {
			floodFillComponent(root, body === constraint.a ? constraint.b : constraint.a);
		}
	} else {
		assertSoft(otherRoot === root, 'Internal Error: Inconsistency dectected in the contact graph.');
	}
}

function componentActive(root: Body, threshold: number): boolean {
	for (let body: Body | null = root; body; body = body.sleeping.next) {
		if (body.sleeping.idleTime < threshold) return true;
	}

	return false;
}

/**
 * The basic unit of simulation. Bodies, shapes and constraints are added to a space, which
 * steps them forward in time.
 *
 * The fields mirror cpSpace and are private API: read and write them through the accessors.
 */
export class Space {
	iterations = 10;
	gravity: Vect = vzero;
	damping = 1;

	idleSpeedThreshold = 0;
	sleepTimeThreshold = Infinity;

	collisionSlop = Math.fround(0.1);
	collisionBias = DEFAULT_ERROR_BIAS;
	collisionPersistence: Timestamp = 3;

	userData: unknown = null;

	stamp: Timestamp = 0;
	currDt = 0;

	dynamicBodies: Body[] = [];
	staticBodies: Body[] = [];
	rousedBodies: Body[] = [];
	sleepingComponents: Body[] = [];

	shapeIDCounter = 0;
	staticShapes: SpatialIndex<Shape>;
	dynamicShapes: SpatialIndex<Shape>;

	constraints: Constraint[] = [];

	arbiters: Arbiter[] = [];
	cachedArbiters = new HashSet<ShapePair, Arbiter>(0, arbiterSetEql);

	locked = 0;

	usesWildcards = false;
	/** Handlers keyed by both orders of their type pair. */
	collisionHandlers = new Map<CollisionType, Map<CollisionType, CollisionHandler>>();
	defaultHandler: CollisionHandler = { ...collisionHandlerDoNothing };

	skipPostStep = false;
	postStepCallbacks: (PostStepCallback | null)[] = [];

	staticBody: Body;

	private readonly collideShapesFunc: SpatialIndexQueryFunc<Shape, Shape> = (a, b, id) => this.collideShapes(a, b, id);

	constructor() {
		this.staticShapes = new BBTree<Shape>(shapeGetBB, null);
		const dynamicShapes = new BBTree<Shape>(shapeGetBB, this.staticShapes);
		dynamicShapes.setVelocityFunc(shapeVelocityFunc);
		this.dynamicShapes = dynamicShapes;

		const staticBody = new Body(0, 0);
		staticBody.setType(BodyType.Static);
		this.staticBody = staticBody;
		staticBody.space = this;
	}

	/** Number of iterations to use in the impulse solver to solve contacts and other constraints. */
	getIterations(): number {
		return this.iterations;
	}

	setIterations(iterations: number): void {
		assertHard(iterations > 0, 'Iterations must be positive and non-zero.');
		this.iterations = iterations;
	}

	/** Gravity to pass to rigid bodies when integrating velocity. */
	getGravity(): Vect {
		return this.gravity;
	}

	setGravity(gravity: Vect): void {
		this.gravity = gravity;

		// Wake up all of the bodies since the gravity changed. Activating a component removes it
		// from the list by swapping in the last entry, so walk the list from the end.
		const components = this.sleepingComponents;
		for (let i = components.length - 1; i >= 0; i--) {
			components[i].activate();
		}
	}

	/**
	 * Fraction of velocity bodies retain each second. 0.9 means each body's velocity drops 10%
	 * per second. The default of 1.0 means no damping is applied.
	 */
	getDamping(): number {
		return this.damping;
	}

	setDamping(damping: number): void {
		assertHard(damping >= 0, 'Damping must be positive.');
		this.damping = damping;
	}

	/** Speed threshold for a body to be considered idle. 0 lets the space guess one based on gravity. */
	getIdleSpeedThreshold(): number {
		return this.idleSpeedThreshold;
	}

	setIdleSpeedThreshold(idleSpeedThreshold: number): void {
		this.idleSpeedThreshold = idleSpeedThreshold;
	}

	/**
	 * Time a group of bodies must remain idle in order to fall asleep. The default of Infinity
	 * disables the sleeping algorithm.
	 */
	getSleepTimeThreshold(): number {
		return this.sleepTimeThreshold;
	}

	setSleepTimeThreshold(sleepTimeThreshold: number): void {
		this.sleepTimeThreshold = sleepTimeThreshold;
	}

	/**
	 * Amount of encouraged penetration between colliding shapes, used to reduce oscillating
	 * contacts and keep the collision cache warm. Defaults to 0.1.
	 */
	getCollisionSlop(): number {
		return this.collisionSlop;
	}

	setCollisionSlop(collisionSlop: number): void {
		this.collisionSlop = collisionSlop;
	}

	/**
	 * How fast overlapping shapes are pushed apart, as the fraction of the error remaining after
	 * each second. Defaults to pow(1.0 - 0.1, 60.0): 10% of overlap is fixed each frame at 60Hz.
	 */
	getCollisionBias(): number {
		return this.collisionBias;
	}

	setCollisionBias(collisionBias: number): void {
		this.collisionBias = collisionBias;
	}

	/** Number of frames that contact information should persist. Defaults to 3. */
	getCollisionPersistence(): Timestamp {
		return this.collisionPersistence;
	}

	setCollisionPersistence(collisionPersistence: Timestamp): void {
		this.collisionPersistence = collisionPersistence;
	}

	getUserData(): unknown {
		return this.userData;
	}

	setUserData(userData: unknown): void {
		this.userData = userData;
	}

	/** The static body the space provides for convenience. It is not in the body lists. */
	getStaticBody(): Body {
		return this.staticBody;
	}

	/** The current (or most recent) time step. */
	getCurrentTimeStep(): number {
		return this.currDt;
	}

	/** True from inside a callback when objects cannot be added or removed. */
	isLocked(): boolean {
		return this.locked > 0;
	}

	assertUnlocked(): void {
		assertHard(
			!this.locked,
			'This operation cannot be done safely during a call to Space.step() or during a query. Put these calls into a post-step callback.',
		);
	}

	arrayForBodyType(type: BodyType): Body[] {
		return type === BodyType.Static ? this.staticBodies : this.dynamicBodies;
	}

	lookupHandler(a: CollisionType, b: CollisionType, defaultValue: CollisionHandler): CollisionHandler {
		return this.collisionHandlers.get(a)?.get(b) ?? defaultValue;
	}

	private insertHandler(handler: CollisionHandler): CollisionHandler {
		const existing = this.collisionHandlers.get(handler.typeA)?.get(handler.typeB);
		if (existing) return existing;

		for (const [a, b] of [[handler.typeA, handler.typeB], [handler.typeB, handler.typeA]]) {
			let byB = this.collisionHandlers.get(a);
			if (!byB) {
				byB = new Map();
				this.collisionHandlers.set(a, byB);
			}
			byB.set(b, handler);
		}
		return handler;
	}

	private useWildcardDefaultHandler(): void {
		// Spaces use the slightly faster "do nothing" default handler until wildcards are potentially needed.
		if (!this.usesWildcards) {
			this.usesWildcards = true;
			Object.assign(this.defaultHandler, collisionHandlerDefault);
		}
	}

	/** The handler called for all collisions that no more specific handler matches. */
	addDefaultCollisionHandler(): CollisionHandler {
		this.useWildcardDefaultHandler();
		return this.defaultHandler;
	}

	/**
	 * Create or return the existing handler for collisions between shapes with types a and b.
	 * If wildcard handlers are used with either type, the custom handler is responsible for
	 * invoking them.
	 */
	addCollisionHandler(a: CollisionType, b: CollisionType): CollisionHandler {
		return this.insertHandler({
			typeA: a,
			typeB: b,
			beginFunc: defaultBegin,
			preSolveFunc: defaultPreSolve,
			postSolveFunc: defaultPostSolve,
			separateFunc: defaultSeparate,
			userData: null,
		});
	}

	/** Create or return the existing wildcard handler for the specified type. */
	addWildcardHandler(type: CollisionType): CollisionHandler {
		this.useWildcardDefaultHandler();

		return this.insertHandler({
			typeA: type,
			typeB: WILDCARD_COLLISION_TYPE,
			beginFunc: alwaysCollide,
			preSolveFunc: alwaysCollide,
			postSolveFunc: doNothing,
			separateFunc: doNothing,
			userData: null,
		});
	}

	/** Add a collision shape. A shape attached to a static body is added as a static shape. */
	addShape<T extends Shape>(shape: T): T {
		assertHard(shape.space !== this, 'You have already added this shape to this space. You must not add it a second time.');
		assertHard(!shape.space, 'You have already added this shape to another space. You cannot add it to a second.');

		const body = shape.body;
		assertHard(body !== null, "The shape's body is not defined.");
		assertHard(body.space === this, "The shape's body must be added to the space before the shape.");
		this.assertUnlocked();

		const isStatic = body.getType() === BodyType.Static;
		if (!isStatic) body.activate();
		body.addShape(shape);

		shape.hashid = this.shapeIDCounter++;
		shape.update(body.transform);
		(isStatic ? this.staticShapes : this.dynamicShapes).insert(shape, shape.hashid);
		shape.space = this;

		return shape;
	}

	addBody(body: Body): Body {
		assertHard(body.space !== this, 'You have already added this body to this space. You must not add it a second time.');
		assertHard(!body.space, 'You have already added this body to another space. You cannot add it to a second.');
		this.assertUnlocked();

		this.arrayForBodyType(body.getType()).push(body);
		body.space = this;

		return body;
	}

	addConstraint<T extends Constraint>(constraint: T): T {
		assertHard(constraint.space !== this, 'You have already added this constraint to this space. You must not add it a second time.');
		assertHard(!constraint.space, 'You have already added this constraint to another space. You cannot add it to a second.');
		this.assertUnlocked();

		const a = constraint.a;
		const b = constraint.b;

		a.activate();
		b.activate();
		this.constraints.push(constraint);

		// Push onto the heads of the bodies' constraint lists.
		constraint.nextA = a.constraintList;
		a.constraintList = constraint;
		constraint.nextB = b.constraintList;
		b.constraintList = constraint;
		constraint.space = this;

		return constraint;
	}

	/** Removes the cached arbiters of body, or only those involving filter if given. */
	filterArbiters(body: Body, filter: Shape | null): void {
		this.lock();
		this.cachedArbiters.filter(arb => {
			// Match on the filter shape, or if it's null the filter body.
			if (
				(body === arb.bodyA && (filter === arb.a || filter === null)) ||
				(body === arb.bodyB && (filter === arb.b || filter === null))
			) {
				// Call separate when removing shapes.
				if (filter && arb.state !== ArbiterState.Cached) {
					// Invalidate the arbiter since one of the shapes was removed.
					arb.state = ArbiterState.Invalidated;

					const handler = arb.handler;
					handler.separateFunc(arb, this, handler.userData);
				}

				arb.unthread();
				arrayDeleteObj(this.arbiters, arb);
				return false;
			}

			return true;
		});
		this.unlock(true);
	}

	removeShape(shape: Shape): void {
		assertHard(this.containsShape(shape), 'Cannot remove a shape that was not added to the space. (Removed twice maybe?)');
		this.assertUnlocked();

		const body = bodyOf(shape);
		const isStatic = body.getType() === BodyType.Static;
		if (isStatic) {
			body.activateStatic(shape);
		} else {
			body.activate();
		}

		body.removeShape(shape);
		this.filterArbiters(body, shape);
		(isStatic ? this.staticShapes : this.dynamicShapes).remove(shape, shape.hashid);
		shape.space = null;
		shape.hashid = 0;
	}

	removeBody(body: Body): void {
		assertHard(body !== this.staticBody, 'Cannot remove the designated static body for the space.');
		assertHard(this.containsBody(body), 'Cannot remove a body that was not added to the space. (Removed twice maybe?)');
		this.assertUnlocked();

		body.activate();
		arrayDeleteObj(this.arrayForBodyType(body.getType()), body);
		body.space = null;
	}

	removeConstraint(constraint: Constraint): void {
		assertHard(this.containsConstraint(constraint), 'Cannot remove a constraint that was not added to the space. (Removed twice maybe?)');
		this.assertUnlocked();

		constraint.a.activate();
		constraint.b.activate();
		arrayDeleteObj(this.constraints, constraint);

		constraint.a.removeConstraint(constraint);
		constraint.b.removeConstraint(constraint);
		constraint.space = null;
	}

	containsShape(shape: Shape): boolean {
		return shape.space === this;
	}

	containsBody(body: Body): boolean {
		return body.space === this;
	}

	containsConstraint(constraint: Constraint): boolean {
		return constraint.space === this;
	}

	/** Calls func for each body in the space, including sleeping ones. */
	eachBody(func: (body: Body) => void): void {
		this.lock();

		const bodies = this.dynamicBodies;
		for (let i = 0; i < bodies.length; i++) func(bodies[i]);

		const otherBodies = this.staticBodies;
		for (let i = 0; i < otherBodies.length; i++) func(otherBodies[i]);

		const components = this.sleepingComponents;
		for (let i = 0; i < components.length; i++) {
			let body: Body | null = components[i];
			while (body) {
				const next: Body | null = body.sleeping.next;
				func(body);
				body = next;
			}
		}

		this.unlock(true);
	}

	eachShape(func: (shape: Shape) => void): void {
		this.lock();
		this.dynamicShapes.each(func);
		this.staticShapes.each(func);
		this.unlock(true);
	}

	eachConstraint(func: (constraint: Constraint) => void): void {
		this.lock();

		const constraints = this.constraints;
		for (let i = 0; i < constraints.length; i++) func(constraints[i]);

		this.unlock(true);
	}

	/** Update the collision detection info for the static shapes in the space. */
	reindexStatic(): void {
		assertHard(!this.locked, 'You cannot manually reindex objects while the space is locked. Wait until the current query or step is complete.');

		this.staticShapes.each(shape => shape.cacheBB());
		this.staticShapes.reindex();
	}

	/** Update the collision detection data for a specific shape in the space. */
	reindexShape(shape: Shape): void {
		assertHard(!this.locked, 'You cannot manually reindex objects while the space is locked. Wait until the current query or step is complete.');

		shape.cacheBB();

		// Attempt to rehash the shape in both hashes.
		this.dynamicShapes.reindexObject(shape, shape.hashid);
		this.staticShapes.reindexObject(shape, shape.hashid);
	}

	/** Update the collision detection data for all shapes attached to a body. */
	reindexShapesForBody(body: Body): void {
		for (let shape = body.shapeList; shape; shape = shape.next) this.reindexShape(shape);
	}

	/** Switch the space to use a spatial hash as its spatial index. */
	useSpatialHash(dim: number, count: number): void {
		const staticShapes = new SpaceHash<Shape>(dim, count, shapeGetBB, null);
		const dynamicShapes = new SpaceHash<Shape>(dim, count, shapeGetBB, staticShapes);

		this.staticShapes.each(shape => staticShapes.insert(shape, shape.hashid));
		this.dynamicShapes.each(shape => dynamicShapes.insert(shape, shape.hashid));

		this.staticShapes = staticShapes;
		this.dynamicShapes = dynamicShapes;
	}

	/**
	 * Schedule a post-step callback to be called when step() finishes. Only one callback can be
	 * registered per unique key. Returns true only if key has never been scheduled before.
	 * func may be null to only mark key as being used.
	 */
	addPostStepCallback(func: PostStepFunc | null, key: unknown, data: unknown): boolean {
		assertWarn(
			this.locked > 0,
			'Adding a post-step callback when the space is not locked is unnecessary. ' +
			'Post-step callbacks will not called until the end of the next call to Space.step() or the next query.',
		);

		if (this.getPostStepCallback(key)) return false;

		this.postStepCallbacks.push({ func: func ?? doNothing, key, data });
		return true;
	}

	private getPostStepCallback(key: unknown): PostStepCallback | null {
		for (const callback of this.postStepCallbacks) {
			if (callback && callback.key === key) return callback;
		}
		return null;
	}

	lock(): void {
		this.locked++;
	}

	unlock(runPostStep: boolean): void {
		this.locked--;
		assertHard(this.locked >= 0, 'Internal Error: Space lock underflow.');

		if (this.locked !== 0) return;

		const waking = this.rousedBodies;
		for (let i = 0, count = waking.length; i < count; i++) {
			this.activateBody(waking[i]);
		}
		waking.length = 0;

		if (runPostStep && !this.skipPostStep) {
			this.skipPostStep = true;

			const arr = this.postStepCallbacks;
			for (let i = 0; i < arr.length; i++) {
				const callback = arr[i];
				assertSoft(callback !== null, 'Internal Error: Post-step callback processed twice.');

				// Null the func in case calling it runs the post-step callbacks again.
				const func = callback.func;
				callback.func = null;
				if (func) func(this, callback.key, callback.data);

				arr[i] = null;
			}

			arr.length = 0;
			this.skipPostStep = false;
		}
	}

	uncacheArbiter(arb: Arbiter): void {
		this.cachedArbiters.remove(arbiterHash(arb.a, arb.b), [arb.a, arb.b]);
		arrayDeleteObj(this.arbiters, arb);
	}

	activateBody(body: Body): void {
		assertHard(body.getType() === BodyType.Dynamic, 'Internal error: Attempting to activate a non-dynamic body.');

		if (this.locked) {
			// activateBody() is called again once the space is unlocked.
			if (!this.rousedBodies.includes(body)) this.rousedBodies.push(body);
			return;
		}

		assertSoft(body.sleeping.root === null && body.sleeping.next === null, 'Internal error: Activating body non-NULL node pointers.');
		this.dynamicBodies.push(body);

		for (let shape = body.shapeList; shape; shape = shape.next) {
			this.staticShapes.remove(shape, shape.hashid);
			this.dynamicShapes.insert(shape, shape.hashid);
		}

		for (let arb = body.arbiterList; arb; arb = arbiterNext(arb, body)) {
			const bodyA = arb.bodyA;

			// Arbiters are shared between two bodies that are always woken up together. bodyA owns
			// the arbiter so it is restored once, except when it's static since static bodies
			// never sleep.
			if (body === bodyA || bodyA.getType() === BodyType.Static) {
				// Reinsert the arbiter into the arbiter cache.
				const a = arb.a;
				const b = arb.b;
				this.cachedArbiters.insert(arbiterHash(a, b), [a, b], () => arb);

				// Update the arbiter's state.
				arb.stamp = this.stamp;
				this.arbiters.push(arb);
			}
		}

		for (let constraint = body.constraintList; constraint; constraint = constraintNext(constraint, body)) {
			const bodyA = constraint.a;
			if (body === bodyA || bodyA.getType() === BodyType.Static) this.constraints.push(constraint);
		}
	}

	deactivateBody(body: Body): void {
		assertHard(body.getType() === BodyType.Dynamic, 'Internal error: Attempting to deactivate a non-dynamic body.');

		arrayDeleteObj(this.dynamicBodies, body);

		for (let shape = body.shapeList; shape; shape = shape.next) {
			this.dynamicShapes.remove(shape, shape.hashid);
			this.staticShapes.insert(shape, shape.hashid);
		}

		for (let arb = body.arbiterList; arb; arb = arbiterNext(arb, body)) {
			const bodyA = arb.bodyA;
			if (body === bodyA || bodyA.getType() === BodyType.Static) this.uncacheArbiter(arb);
		}

		for (let constraint = body.constraintList; constraint; constraint = constraintNext(constraint, body)) {
			const bodyA = constraint.a;
			if (body === bodyA || bodyA.getType() === BodyType.Static) arrayDeleteObj(this.constraints, constraint);
		}
	}

	/** Rebuilds the contact graph and puts idle components to sleep if sleeping is enabled. */
	processComponents(dt: number): void {
		const sleep = this.sleepTimeThreshold !== Infinity;
		const bodies = this.dynamicBodies;

		for (const body of bodies) {
			assertSoft(body.sleeping.next === null, 'Internal Error: Dangling next pointer detected in contact graph.');
			assertSoft(body.sleeping.root === null, 'Internal Error: Dangling root pointer detected in contact graph.');
		}

		// Calculate the kinetic energy of all the bodies.
		if (sleep) {
			const dv = this.idleSpeedThreshold;
			const dvsq = dv !== 0 ? dv * dv : vlengthsq(this.gravity) * dt * dt;

			// Update idling and reset component nodes.
			for (const body of bodies) {
				if (body.getType() !== BodyType.Dynamic) continue;

				// Need to deal with infinite mass objects.
				const keThreshold = dvsq !== 0 ? body.m * dvsq : 0;
				body.sleeping.idleTime = body.kineticEnergy() > keThreshold ? 0 : body.sleeping.idleTime + dt;
			}
		}

		// Awaken any sleeping bodies found and then push arbiters to the bodies' lists.
		const arbiters = this.arbiters;
		for (let i = 0, count = arbiters.length; i < count; i++) {
			const arb = arbiters[i];
			const a = arb.bodyA;
			const b = arb.bodyB;

			if (sleep) {
				if (b.getType() === BodyType.Kinematic || a.isSleeping()) a.activate();
				if (a.getType() === BodyType.Kinematic || b.isSleeping()) b.activate();
			}

			a.pushArbiter(arb);
			b.pushArbiter(arb);
		}

		if (sleep) {
			// Bodies should be held active if connected by a joint to a kinematic.
			const constraints = this.constraints;
			for (let i = 0; i < constraints.length; i++) {
				const constraint = constraints[i];
				const a = constraint.a;
				const b = constraint.b;

				if (b.getType() === BodyType.Kinematic) a.activate();
				if (a.getType() === BodyType.Kinematic) b.activate();
			}

			// Generate components and deactivate sleeping ones.
			for (let i = 0; i < bodies.length;) {
				const body = bodies[i];

				if (componentRoot(body) === null) {
					// Flood fill mark the component in the contact graph using this body as the root.
					floodFillComponent(body, body);

					// Check if the component should be put to sleep.
					if (!componentActive(body, this.sleepTimeThreshold)) {
						this.sleepingComponents.push(body);
						for (let other: Body | null = body; other; other = other.sleeping.next) this.deactivateBody(other);

						// deactivateBody() removed the current body from the list. Don't advance i.
						continue;
					}
				}

				i++;

				// Only sleeping bodies retain their component node pointers.
				body.sleeping.root = null;
				body.sleeping.next = null;
			}
		}
	}

	private collideShapes(a: Shape, b: Shape, id: CollisionID): CollisionID {
		// Reject any of the simple cases.
		if (queryReject(a, b)) return id;

		// Narrow-phase collision detection.
		const info = collide(a, b, id);
		// Shapes are not colliding.
		if (info.contacts.length === 0) return info.id;

		// Get an arbiter for the two shapes. This is where the persistent contact magic comes from.
		const arb = this.cachedArbiters.insert(arbiterHash(info.a, info.b), [info.a, info.b], () => new Arbiter(info.a, info.b));
		arb.update(info, this);

		const handler = arb.handler;

		// Call the begin function first if it's the first step.
		if (arb.state === ArbiterState.FirstCollision && !handler.beginFunc(arb, this, handler.userData)) {
			// Permanently ignore the collision until separation.
			arb.ignore();
		}

		if (
			// Ignore the arbiter if it has been flagged.
			!isIgnored(arb) &&
			// Call preSolve.
			handler.preSolveFunc(arb, this, handler.userData) &&
			// Check (again) in case the pre-solve callback called ignore().
			!isIgnored(arb) &&
			// Process, but don't add collisions for sensors.
			!(a.sensor || b.sensor) &&
			// Don't process collisions between two infinite mass bodies. This includes collisions
			// between two kinematic bodies, or a kinematic body and a static body.
			!(bodyOf(a).m === Infinity && bodyOf(b).m === Infinity)
		) {
			this.arbiters.push(arb);
		} else {
			arb.contacts = [];

			// Post-solve callbacks, which normally mark arbiters as used, don't run for sensors
			// or arbiters rejected by pre-solve.
			if (arb.state !== ArbiterState.Ignore) arb.state = ArbiterState.Normal;
		}

		// Time stamp the arbiter so we know it was used recently.
		arb.stamp = this.stamp;
		return info.id;
	}

	/** Filter for cachedArbiters that throws away old arbiters and calls separate callbacks. */
	private arbiterSetFilter(arb: Arbiter): boolean {
		const ticks = this.stamp - arb.stamp;

		const a = arb.bodyA;
		const b = arb.bodyB;

		// Preserve arbiters on sensors and rejected arbiters for sleeping objects.
		// This prevents errant separate callbacks from happening.
		if (
			(a.getType() === BodyType.Static || a.isSleeping()) &&
			(b.getType() === BodyType.Static || b.isSleeping())
		) {
			return true;
		}

		// Arbiter was used last frame, but not this one.
		if (ticks >= 1 && arb.state !== ArbiterState.Cached) {
			arb.state = ArbiterState.Cached;
			const handler = arb.handler;
			handler.separateFunc(arb, this, handler.userData);
		}

		if (ticks >= this.collisionPersistence) {
			arb.contacts = [];
			return false;
		}

		return true;
	}

	/** Step the space forward in time by dt. */
	step(dt: number): void {
		// Don't step if the timestep is 0!
		if (dt === 0) return;

		this.stamp++;

		const prevDt = this.currDt;
		this.currDt = dt;

		const bodies = this.dynamicBodies;
		const constraints = this.constraints;
		const arbiters = this.arbiters;

		// Reset and empty the arbiter list.
		for (let i = 0; i < arbiters.length; i++) {
			const arb = arbiters[i];
			arb.state = ArbiterState.Normal;

			// If both bodies are awake, unthread the arbiter from the contact graph.
			if (!arb.bodyA.isSleeping() && !arb.bodyB.isSleeping()) arb.unthread();
		}
		arbiters.length = 0;

		this.lock();
		{
			// Integrate positions.
			for (let i = 0; i < bodies.length; i++) {
				const body = bodies[i];
				body.positionFunc(body, dt);
			}

			// Find colliding pairs.
			this.dynamicShapes.each(shape => shape.cacheBB());
			this.dynamicShapes.reindexQuery(this.collideShapesFunc);
		}
		this.unlock(false);

		// Rebuild the contact graph (and detect sleeping components if sleeping is enabled).
		this.processComponents(dt);

		this.lock();
		{
			// Clear out old cached arbiters and call separate callbacks.
			this.cachedArbiters.filter(arb => this.arbiterSetFilter(arb));

			// Prestep the arbiters and constraints.
			const slop = this.collisionSlop;
			const biasCoef = 1 - Math.pow(this.collisionBias, dt);
			for (let i = 0; i < arbiters.length; i++) {
				arbiters[i].preStep(dt, slop, biasCoef);
			}

			for (let i = 0; i < constraints.length; i++) {
				const constraint = constraints[i];

				const preSolve = constraint.preSolve;
				if (preSolve) preSolve(constraint, this);

				constraint.preStep(dt);
			}

			// Integrate velocities.
			const damping = Math.pow(this.damping, dt);
			const gravity = this.gravity;
			for (let i = 0; i < bodies.length; i++) {
				const body = bodies[i];
				body.velocityFunc(body, gravity, damping, dt);
			}

			// Apply cached impulses.
			const dtCoef = prevDt === 0 ? 0 : dt / prevDt;
			for (let i = 0; i < arbiters.length; i++) {
				arbiters[i].applyCachedImpulse(dtCoef);
			}

			for (let i = 0; i < constraints.length; i++) {
				constraints[i].applyCachedImpulse(dtCoef);
			}

			this.solveImpulses(dt);

			// Run the constraint post-solve callbacks.
			for (let i = 0; i < constraints.length; i++) {
				const constraint = constraints[i];

				const postSolve = constraint.postSolve;
				if (postSolve) postSolve(constraint, this);
			}

			// Run the post-solve callbacks.
			for (let i = 0; i < arbiters.length; i++) {
				const arb = arbiters[i];

				const handler = arb.handler;
				handler.postSolveFunc(arb, this, handler.userData);
			}
		}
		this.unlock(true);
	}

	/** Runs the impulse solver over this step's arbiters and constraints. */
	protected solveImpulses(dt: number): void {
		const arbiters = this.arbiters;
		const constraints = this.constraints;

		for (let i = 0; i < this.iterations; i++) {
			for (let j = 0; j < arbiters.length; j++) {
				arbiters[j].applyImpulse();
			}

			for (let j = 0; j < constraints.length; j++) {
				constraints[j].applyImpulse(dt);
			}
		}
	}

	/** Query the space at a point and call func for each shape within maxDistance of it. */
	pointQuery(point: Vect, maxDistance: number, filter: ShapeFilter, func: SpacePointQueryFunc): void {
		const query = (_: null, shape: Shape, id: CollisionID): CollisionID => {
			if (!shapeFilterReject(shape.filter, filter)) {
				const info = shape.pointQuery(point);
				if (info.shape && info.distance < maxDistance) func(shape, info.point, info.distance, info.gradient);
			}
			return id;
		};

		const bb = bbNewForCircle(point, fmax(maxDistance, 0));

		this.lock();
		this.dynamicShapes.query(null, bb, query);
		this.staticShapes.query(null, bb, query);
		this.unlock(true);
	}

	/** Query the space at a point and return the nearest shape found, or null if none was within maxDistance. */
	pointQueryNearest(point: Vect, maxDistance: number, filter: ShapeFilter): PointQueryInfo | null {
		let nearest: PointQueryInfo = { shape: null, point: vzero, distance: maxDistance, gradient: vzero };

		const query = (_: null, shape: Shape, id: CollisionID): CollisionID => {
			if (!shapeFilterReject(shape.filter, filter) && !shape.sensor) {
				const info = shape.pointQuery(point);
				if (info.distance < nearest.distance) nearest = info;
			}
			return id;
		};

		const bb = bbNewForCircle(point, fmax(maxDistance, 0));
		this.dynamicShapes.query(null, bb, query);
		this.staticShapes.query(null, bb, query);

		return nearest.shape ? nearest : null;
	}

	/** Directed line segment query (like a raycast), calling func for each shape intersected. */
	segmentQuery(start: Vect, end: Vect, radius: number, filter: ShapeFilter, func: SpaceSegmentQueryFunc): void {
		const query = (_: null, shape: Shape): number => {
			if (!shapeFilterReject(shape.filter, filter)) {
				const info = shape.segmentQueryInfo(start, end, radius);
				if (info.shape) func(shape, info.point, info.normal, info.alpha);
			}
			return 1;
		};

		this.lock();
		this.staticShapes.segmentQuery(null, start, end, 1, query);
		this.dynamicShapes.segmentQuery(null, start, end, 1, query);
		this.unlock(true);
	}

	/** Directed line segment query (like a raycast) returning the first shape hit, or null if none was. */
	segmentQueryFirst(start: Vect, end: Vect, radius: number, filter: ShapeFilter): SegmentQueryInfo | null {
		let first: SegmentQueryInfo = { shape: null, point: end, normal: vzero, alpha: 1 };

		const query = (_: null, shape: Shape): number => {
			if (!shapeFilterReject(shape.filter, filter) && !shape.sensor) {
				const info = shape.segmentQueryInfo(start, end, radius);
				if (info.shape && info.alpha < first.alpha) first = info;
			}
			return first.alpha;
		};

		this.staticShapes.segmentQuery(null, start, end, 1, query);
		this.dynamicShapes.segmentQuery(null, start, end, first.alpha, query);

		return first.shape ? first : null;
	}

	/** Fast rectangle query calling func for each shape whose bounding box overlaps bb. */
	bbQuery(bb: BB, filter: ShapeFilter, func: SpaceBBQueryFunc): void {
		const query = (_: null, shape: Shape, id: CollisionID): CollisionID => {
			if (!shapeFilterReject(shape.filter, filter) && bbIntersects(bb, shape.bb)) func(shape);
			return id;
		};

		this.lock();
		this.dynamicShapes.query(null, bb, query);
		this.staticShapes.query(null, bb, query);
		this.unlock(true);
	}

	/**
	 * Query for shapes overlapping shape, calling func (if given) for each one found. Returns
	 * true if any non-sensor collision was found.
	 */
	shapeQuery(shape: Shape, func: SpaceShapeQueryFunc | null): boolean {
		const body = shape.body;
		const bb = body ? shape.update(body.transform) : shape.bb;
		let anyCollision = false;

		const query = (a: Shape, b: Shape, id: CollisionID): CollisionID => {
			if (shapeFilterReject(a.filter, b.filter) || a === b) return id;

			const set = shapesCollide(a, b);
			if (set.points.length > 0) {
				if (func) func(b, set);
				anyCollision = !(a.sensor || b.sensor);
			}

			return id;
		};

		this.lock();
		this.dynamicShapes.query(shape, bb, query);
		this.staticShapes.query(shape, bb, query);
		this.unlock(true);

		return anyCollision;
	}

	/** Debug draw the current state of the space using the supplied drawing options. */
	debugDraw(options: SpaceDebugDrawOptions): void {
		spaceDebugDraw(this, options);
	}
}
