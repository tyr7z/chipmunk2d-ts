import type { Body } from './body.js';
import type { CollisionInfo, Contact } from './collision.js';
import { hash64Eql } from './hash64.js';
import { applyBiasImpulses, applyImpulses, kScalar, normalRelativeVelocity, relativeVelocity } from './impulse.js';
import type { ContactPoint, ContactPointSet, Shape } from './shape.js';
import type { Space } from './space.js';
import { type CollisionType, WILDCARD_COLLISION_TYPE, assertHard, fclamp, fmax, fmin } from './types.js';
import { type Vect, v, vadd, vdot, vmult, vneg, vperp, vrotate, vsub, vzero } from './vect.js';

/**
 * Collision begin callback. Returning false causes the collision to be ignored until the
 * separate callback is called when the objects stop colliding.
 */
export type CollisionBeginFunc = (arb: Arbiter, space: Space, userData: unknown) => boolean;
/** Collision pre-solve callback. Returning false causes the collision to be ignored until the next step. */
export type CollisionPreSolveFunc = (arb: Arbiter, space: Space, userData: unknown) => boolean;
/** Collision post-solve callback. */
export type CollisionPostSolveFunc = (arb: Arbiter, space: Space, userData: unknown) => void;
/** Collision separate callback. */
export type CollisionSeparateFunc = (arb: Arbiter, space: Space, userData: unknown) => void;

/**
 * Callbacks for collisions between shapes with a pair of collision types. Returned by the
 * Space addCollisionHandler methods; assign the callbacks you need on the returned object.
 */
export interface CollisionHandler {
	/** Collision type of the shape passed first to the callbacks. Read only. */
	readonly typeA: CollisionType;
	/** Collision type of the shape passed second to the callbacks. Read only. */
	readonly typeB: CollisionType;
	/** Called when two shapes with these types begin colliding. */
	beginFunc: CollisionBeginFunc;
	/** Called each step the shapes are colliding, before the solver runs, so it can affect the outcome. */
	preSolveFunc: CollisionPreSolveFunc;
	/** Called each step the shapes are colliding, after the solver runs, to read back collision information. */
	postSolveFunc: CollisionPostSolveFunc;
	/** Called when two shapes with these types stop colliding. */
	separateFunc: CollisionSeparateFunc;
	/** Passed to all of the callbacks. */
	userData: unknown;
}

export const alwaysCollide = (): boolean => true;
export const doNothing = (): void => {};

/** Handler used when no other handler matches and no wildcard handlers have been added. */
export const collisionHandlerDoNothing: CollisionHandler = Object.freeze({
	typeA: WILDCARD_COLLISION_TYPE,
	typeB: WILDCARD_COLLISION_TYPE,
	beginFunc: alwaysCollide,
	preSolveFunc: alwaysCollide,
	postSolveFunc: doNothing,
	separateFunc: doNothing,
	userData: null,
});

export enum ArbiterState {
	/** Arbiter is active and it's the first collision. */
	FirstCollision,
	/** Arbiter is active and it's not the first collision. */
	Normal,
	/** Collision has been explicitly ignored, by returning false from a begin callback or calling ignore(). */
	Ignore,
	/** Collision is no longer active. A space caches an arbiter for up to collisionPersistence more steps. */
	Cached,
	/** Collision arbiter is invalid because one of the shapes was removed. */
	Invalidated,
}

export interface ArbiterThread {
	next: Arbiter | null;
	prev: Arbiter | null;
}

function unthreadHelper(arb: Arbiter, body: Body): void {
	const thread = arb.threadForBody(body);
	const prev = thread.prev;
	const next = thread.next;

	if (prev) {
		prev.threadForBody(body).next = next;
	} else if (body.arbiterList === arb) {
		// Only an arbiter at the head of the list may replace it; this can be called for an
		// arbiter that was never in a list.
		body.arbiterList = next;
	}

	if (next) next.threadForBody(body).prev = prev;

	thread.prev = null;
	thread.next = null;
}

/**
 * Tracks a pair of colliding shapes. Collision handler callbacks receive arbiters to read or
 * change the collision. An arbiter persists until the shapes separate.
 *
 * The fields mirror cpArbiter and are private API: read and write them through the accessors.
 */
export class Arbiter {
	e = 0;
	u = 0;
	surfaceVr: Vect = vzero;

	data: unknown = null;

	bodyA: Body;
	bodyB: Body;

	threadA: ArbiterThread = { next: null, prev: null };
	threadB: ArbiterThread = { next: null, prev: null };

	contacts: Contact[] = [];
	n: Vect = vzero;

	// Regular, wildcard A and wildcard B collision handlers.
	handler: CollisionHandler = collisionHandlerDoNothing;
	handlerA: CollisionHandler = collisionHandlerDoNothing;
	handlerB: CollisionHandler = collisionHandlerDoNothing;

	swapped = false;

	stamp = 0;
	state = ArbiterState.FirstCollision;

	constructor(public a: Shape, public b: Shape) {
		assertHard(a.body !== null && b.body !== null, 'Colliding shapes must be attached to bodies.');
		this.bodyA = a.body;
		this.bodyB = b.body;
	}

	threadForBody(body: Body): ArbiterThread {
		return this.bodyA === body ? this.threadA : this.threadB;
	}

	unthread(): void {
		unthreadHelper(this, this.bodyA);
		unthreadHelper(this, this.bodyB);
	}

	/** Returns true if this is the first step a pair of objects started colliding. */
	isFirstContact(): boolean {
		return this.state === ArbiterState.FirstCollision;
	}

	/** Returns true if the separate callback is due to a shape being removed from the space. */
	isRemoval(): boolean {
		return this.state === ArbiterState.Invalidated;
	}

	/** Number of contact points. Zero inside a separate callback. */
	getCount(): number {
		return this.state < ArbiterState.Cached ? this.contacts.length : 0;
	}

	getNormal(): Vect {
		return vmult(this.n, this.swapped ? -1 : 1);
	}

	/** Position of the ith contact point on the surface of the first shape. */
	getPointA(i: number): Vect {
		assertHard(0 <= i && i < this.getCount(), 'Index error: The specified contact index is invalid for this arbiter');
		return vadd(this.bodyA.p, this.contacts[i].r1);
	}

	/** Position of the ith contact point on the surface of the second shape. */
	getPointB(i: number): Vect {
		assertHard(0 <= i && i < this.getCount(), 'Index error: The specified contact index is invalid for this arbiter');
		return vadd(this.bodyB.p, this.contacts[i].r2);
	}

	/** Depth of the ith contact point. */
	getDepth(i: number): number {
		assertHard(0 <= i && i < this.getCount(), 'Index error: The specified contact index is invalid for this arbiter');

		const con = this.contacts[i];
		return vdot(vadd(vsub(con.r2, con.r1), vsub(this.bodyB.p, this.bodyA.p)), this.n);
	}

	getContactPointSet(): ContactPointSet {
		const count = this.getCount();
		const swapped = this.swapped;
		const n = this.n;

		const points: ContactPoint[] = [];
		for (let i = 0; i < count; i++) {
			// Contact points are relative to body CoGs.
			const p1 = vadd(this.bodyA.p, this.contacts[i].r1);
			const p2 = vadd(this.bodyB.p, this.contacts[i].r2);

			points.push({
				pointA: swapped ? p2 : p1,
				pointB: swapped ? p1 : p2,
				distance: vdot(vsub(p2, p1), n),
			});
		}

		return { normal: swapped ? vneg(n) : n, points };
	}

	/** Replace the contact point set. This can be a very powerful feature, but use it with caution! */
	setContactPointSet(set: ContactPointSet): void {
		const count = set.points.length;
		assertHard(count === this.contacts.length, 'The number of contact points cannot be changed.');

		const swapped = this.swapped;
		this.n = swapped ? vneg(set.normal) : set.normal;

		for (let i = 0; i < count; i++) {
			// Convert back to CoG relative offsets.
			const p1 = set.points[i].pointA;
			const p2 = set.points[i].pointB;

			this.contacts[i].r1 = vsub(swapped ? p2 : p1, this.bodyA.p);
			this.contacts[i].r2 = vsub(swapped ? p1 : p2, this.bodyB.p);
		}
	}

	/**
	 * Total impulse including friction applied by this arbiter. Only call it from a post-solve,
	 * post-step or Body.eachArbiter() callback.
	 */
	totalImpulse(): Vect {
		const n = this.n;
		let sum = vzero;

		for (let i = 0, count = this.getCount(); i < count; i++) {
			const con = this.contacts[i];
			sum = vadd(sum, vrotate(n, v(con.jnAcc, con.jtAcc)));
		}

		return this.swapped ? sum : vneg(sum);
	}

	/**
	 * Energy lost in the collision including static, but not dynamic friction. Only call it from
	 * a post-solve, post-step or Body.eachArbiter() callback.
	 */
	totalKE(): number {
		const eCoef = (1 - this.e) / (1 + this.e);
		let sum = 0;

		for (let i = 0, count = this.getCount(); i < count; i++) {
			const con = this.contacts[i];
			const jnAcc = con.jnAcc;
			const jtAcc = con.jtAcc;

			sum += eCoef * jnAcc * jnAcc / con.nMass + jtAcc * jtAcc / con.tMass;
		}

		return sum;
	}

	/**
	 * Mark a collision pair to be ignored until the two objects separate. Pre-solve and
	 * post-solve callbacks will not be called, but the separate callback will be.
	 * Returns false so a begin or pre-solve callback can `return arb.ignore()`.
	 */
	ignore(): boolean {
		this.state = ArbiterState.Ignore;
		return false;
	}

	/** Restitution (elasticity) that will be applied to the pair of colliding objects. */
	getRestitution(): number {
		return this.e;
	}

	setRestitution(restitution: number): void {
		this.e = restitution;
	}

	/** Friction coefficient that will be applied to the pair of colliding objects. */
	getFriction(): number {
		return this.u;
	}

	setFriction(friction: number): void {
		this.u = friction;
	}

	/** Relative surface velocity of the two shapes in contact. */
	getSurfaceVelocity(): Vect {
		return vmult(this.surfaceVr, this.swapped ? -1 : 1);
	}

	/**
	 * Override the relative surface velocity of the two shapes in contact. By default it's the
	 * difference of the two surface velocities clamped to the tangent plane.
	 */
	setSurfaceVelocity(vr: Vect): void {
		this.surfaceVr = vmult(vr, this.swapped ? -1 : 1);
	}

	/** User data associated with this pair of colliding objects. */
	getUserData(): unknown {
		return this.data;
	}

	setUserData(userData: unknown): void {
		this.data = userData;
	}

	/** The colliding shapes, in the order of the collision types the handler was registered with. */
	getShapes(): [Shape, Shape] {
		return this.swapped ? [this.b, this.a] : [this.a, this.b];
	}

	/** The colliding bodies, in the order of the collision types the handler was registered with. */
	getBodies(): [Body, Body] {
		return this.swapped ? [this.bodyB, this.bodyA] : [this.bodyA, this.bodyB];
	}

	/** Invokes the wildcard begin callback for the first collision type. Custom handlers must call it explicitly. */
	callWildcardBeginA(space: Space): boolean {
		const handler = this.handlerA;
		return handler.beginFunc(this, space, handler.userData);
	}

	/** Invokes the wildcard begin callback for the second collision type. Custom handlers must call it explicitly. */
	callWildcardBeginB(space: Space): boolean {
		const handler = this.handlerB;
		this.swapped = !this.swapped;
		const retval = handler.beginFunc(this, space, handler.userData);
		this.swapped = !this.swapped;
		return retval;
	}

	callWildcardPreSolveA(space: Space): boolean {
		const handler = this.handlerA;
		return handler.preSolveFunc(this, space, handler.userData);
	}

	callWildcardPreSolveB(space: Space): boolean {
		const handler = this.handlerB;
		this.swapped = !this.swapped;
		const retval = handler.preSolveFunc(this, space, handler.userData);
		this.swapped = !this.swapped;
		return retval;
	}

	callWildcardPostSolveA(space: Space): void {
		const handler = this.handlerA;
		handler.postSolveFunc(this, space, handler.userData);
	}

	callWildcardPostSolveB(space: Space): void {
		const handler = this.handlerB;
		this.swapped = !this.swapped;
		handler.postSolveFunc(this, space, handler.userData);
		this.swapped = !this.swapped;
	}

	callWildcardSeparateA(space: Space): void {
		const handler = this.handlerA;
		handler.separateFunc(this, space, handler.userData);
	}

	callWildcardSeparateB(space: Space): void {
		const handler = this.handlerB;
		this.swapped = !this.swapped;
		handler.separateFunc(this, space, handler.userData);
		this.swapped = !this.swapped;
	}

	update(info: CollisionInfo, space: Space): void {
		const a = info.a;
		const b = info.b;
		assertHard(a.body !== null && b.body !== null, 'Colliding shapes must be attached to bodies.');

		// For collisions between two similar primitive types, the order could have been swapped since the last frame.
		this.a = a;
		this.bodyA = a.body;
		this.b = b;
		this.bodyB = b.body;

		// Iterate over the possible pairs to look for hash value matches.
		for (const con of info.contacts) {
			// collide() produces absolute positions. Convert them to CoG relative offsets.
			con.r1 = vsub(con.r1, a.body.p);
			con.r2 = vsub(con.r2, b.body.p);

			con.jnAcc = con.jtAcc = 0;

			for (const old of this.contacts) {
				// This could trigger false positives, but is fairly unlikely nor serious if it does.
				if (hash64Eql(con.hash, old.hash)) {
					// Copy the persistent contact information.
					con.jnAcc = old.jnAcc;
					con.jtAcc = old.jtAcc;
				}
			}
		}

		this.contacts = info.contacts;
		this.n = info.n;

		this.e = a.e * b.e;
		this.u = a.u * b.u;

		const surfaceVr = vsub(b.surfaceV, a.surfaceV);
		this.surfaceVr = vsub(surfaceVr, vmult(info.n, vdot(surfaceVr, info.n)));

		const typeA = info.a.collisionType;
		const typeB = info.b.collisionType;
		const defaultHandler = space.defaultHandler;
		const handler = this.handler = space.lookupHandler(typeA, typeB, defaultHandler);

		// Check if the types match, but don't swap for a default handler which use the wildcard for type A.
		const swapped = this.swapped = typeA !== handler.typeA && handler.typeA !== WILDCARD_COLLISION_TYPE;

		if (handler !== defaultHandler || space.usesWildcards) {
			// The order of the main handler swaps the wildcard handlers too. Uffda.
			this.handlerA = space.lookupHandler(swapped ? typeB : typeA, WILDCARD_COLLISION_TYPE, collisionHandlerDoNothing);
			this.handlerB = space.lookupHandler(swapped ? typeA : typeB, WILDCARD_COLLISION_TYPE, collisionHandlerDoNothing);
		}

		// Mark it as new if it's been cached.
		if (this.state === ArbiterState.Cached) this.state = ArbiterState.FirstCollision;
	}

	preStep(dt: number, slop: number, bias: number): void {
		const a = this.bodyA;
		const b = this.bodyB;
		const n = this.n;
		const bodyDelta = vsub(b.p, a.p);

		for (const con of this.contacts) {
			con.nMass = 1 / kScalar(a, b, con.r1, con.r2, n);
			con.tMass = 1 / kScalar(a, b, con.r1, con.r2, vperp(n));

			// Target bias velocity.
			const dist = vdot(vadd(vsub(con.r2, con.r1), bodyDelta), n);
			con.bias = -bias * fmin(0, dist + slop) / dt;
			con.jBias = 0;

			// Target bounce velocity.
			con.bounce = normalRelativeVelocity(a, b, con.r1, con.r2, n) * this.e;
		}
	}

	applyCachedImpulse(dtCoef: number): void {
		if (this.isFirstContact()) return;

		const a = this.bodyA;
		const b = this.bodyB;
		const n = this.n;

		for (const con of this.contacts) {
			const j = vrotate(n, v(con.jnAcc, con.jtAcc));
			applyImpulses(a, b, con.r1, con.r2, vmult(j, dtCoef));
		}
	}

	applyImpulse(): void {
		const a = this.bodyA;
		const b = this.bodyB;
		const n = this.n;
		const surfaceVr = this.surfaceVr;
		const friction = this.u;

		for (const con of this.contacts) {
			const nMass = con.nMass;
			const r1 = con.r1;
			const r2 = con.r2;

			const vb1 = vadd(a.vBias, vmult(vperp(r1), a.wBias));
			const vb2 = vadd(b.vBias, vmult(vperp(r2), b.wBias));
			const vr = vadd(relativeVelocity(a, b, r1, r2), surfaceVr);

			const vbn = vdot(vsub(vb2, vb1), n);
			const vrn = vdot(vr, n);
			const vrt = vdot(vr, vperp(n));

			const jbn = (con.bias - vbn) * nMass;
			const jbnOld = con.jBias;
			con.jBias = fmax(jbnOld + jbn, 0);

			const jn = -(con.bounce + vrn) * nMass;
			const jnOld = con.jnAcc;
			con.jnAcc = fmax(jnOld + jn, 0);

			const jtMax = friction * con.jnAcc;
			const jt = -vrt * con.tMass;
			const jtOld = con.jtAcc;
			con.jtAcc = fclamp(jtOld + jt, -jtMax, jtMax);

			applyBiasImpulses(a, b, r1, r2, vmult(n, con.jBias - jbnOld));
			applyImpulses(a, b, r1, r2, vrotate(n, v(con.jnAcc - jnOld, con.jtAcc - jtOld)));
		}
	}
}
