import type { Arbiter } from './arbiter.js';
import { arrayDeleteObj } from './array.js';
import type { Constraint } from './constraint.js';
import { applyImpulse } from './impulse.js';
import type { Shape } from './shape.js';
import type { Space } from './space.js';
import { type Transform, transformNewTranspose, transformPoint, transformRigidInverse, transformVect } from './transform.js';
import { assertHard, assertSoft, fabs } from './types.js';
import { type Vect, v, vadd, vcross, vdistsq, vdot, vforangle, vlerp, vmult, vperp, vsub, vzero } from './vect.js';

export enum BodyType {
	/**
	 * Affected by gravity, forces, and collisions. This is the default body type.
	 */
	Dynamic,
	/**
	 * Infinite mass, user controlled body that is not affected by gravity, forces or collisions.
	 * It only moves based on its velocity. Dynamic bodies collide normally with kinematic bodies.
	 * Collisions between two kinematic bodies, or a kinematic and a static body, produce
	 * collision callbacks but no collision response.
	 */
	Kinematic,
	/**
	 * A body that never (or rarely) moves. If you move a static body, you must call one of the
	 * Space reindex methods. Static bodies don't produce callbacks when colliding with each other.
	 */
	Static,
}

/** Rigid body velocity update function type. */
export type BodyVelocityFunc = (body: Body, gravity: Vect, damping: number, dt: number) => void;
/** Rigid body position update function type. */
export type BodyPositionFunc = (body: Body, dt: number) => void;

const defaultVelocityFunc: BodyVelocityFunc = (body, gravity, damping, dt) => body.updateVelocity(gravity, damping, dt);
const defaultPositionFunc: BodyPositionFunc = (body, dt) => body.updatePosition(dt);

function assertSaneVect(p: Vect, message: string): void {
	assertHard(p.x === p.x && p.y === p.y, message);
	assertHard(fabs(p.x) !== Infinity && fabs(p.y) !== Infinity, message);
}

/** The next arbiter in body's contact graph list. */
export function arbiterNext(node: Arbiter, body: Body): Arbiter | null {
	return node.bodyA === body ? node.threadA.next : node.threadB.next;
}

/** The next constraint in body's constraint list. */
export function constraintNext(node: Constraint, body: Body): Constraint | null {
	return node.a === body ? node.nextA : node.nextB;
}

/**
 * A rigid body holds the physical properties of an object: its mass, and the position and
 * velocity of its center of gravity. Collision shapes attached to it give it a shape.
 *
 * The fields mirror cpBody and are private API: read and write them through the accessors.
 */
export class Body {
	velocityFunc: BodyVelocityFunc = defaultVelocityFunc;
	positionFunc: BodyPositionFunc = defaultPositionFunc;

	m = 0;
	mInv = 0;
	i = 0;
	iInv = 0;

	/** Center of gravity in body local coordinates. */
	cog: Vect = vzero;

	/** Position of the center of gravity. */
	p: Vect = vzero;
	v: Vect = vzero;
	f: Vect = vzero;

	/** Angle, angular velocity and torque (radians). */
	a = 0;
	w = 0;
	t = 0;

	transform: Transform = transformNewTranspose(1, 0, 0, 0, 1, 0);

	userData: unknown = null;

	/** Pseudo-velocities used to push overlapping shapes apart without adding energy. */
	vBias: Vect = vzero;
	wBias = 0;

	space: Space | null = null;

	shapeList: Shape | null = null;
	arbiterList: Arbiter | null = null;
	constraintList: Constraint | null = null;

	sleeping: { root: Body | null; next: Body | null; idleTime: number } = { root: null, next: null, idleTime: 0 };

	constructor(mass: number, moment: number) {
		// Setters run after field initialization so their sanity checks see valid data.
		this.setMass(mass);
		this.setMoment(moment);
		this.setAngle(0);
	}

	/** A new kinematic body. */
	static newKinematic(): Body {
		const body = new Body(0, 0);
		body.setType(BodyType.Kinematic);
		return body;
	}

	/** A new static body. */
	static newStatic(): Body {
		const body = new Body(0, 0);
		body.setType(BodyType.Static);
		return body;
	}

	private sanityCheck(): void {
		assertHard(this.m === this.m && this.mInv === this.mInv, "Body's mass is NaN.");
		assertHard(this.i === this.i && this.iInv === this.iInv, "Body's moment is NaN.");
		assertHard(this.m >= 0, "Body's mass is negative.");
		assertHard(this.i >= 0, "Body's moment is negative.");

		assertSaneVect(this.p, "Body's position is invalid.");
		assertSaneVect(this.v, "Body's velocity is invalid.");
		assertSaneVect(this.f, "Body's force is invalid.");

		assertHard(this.a === this.a && fabs(this.a) !== Infinity, "Body's angle is invalid.");
		assertHard(this.w === this.w && fabs(this.w) !== Infinity, "Body's angular velocity is invalid.");
		assertHard(this.t === this.t && fabs(this.t) !== Infinity, "Body's torque is invalid.");
	}

	isSleeping(): boolean {
		return this.sleeping.root !== null;
	}

	getType(): BodyType {
		if (this.sleeping.idleTime === Infinity) return BodyType.Static;
		if (this.m === Infinity) return BodyType.Kinematic;
		return BodyType.Dynamic;
	}

	setType(type: BodyType): void {
		const oldType = this.getType();
		if (oldType === type) return;

		// Static bodies have their idle timers set to infinity.
		this.sleeping.idleTime = type === BodyType.Static ? Infinity : 0;

		if (type === BodyType.Dynamic) {
			this.m = this.i = 0;
			this.mInv = this.iInv = Infinity;

			this.accumulateMassFromShapes();
		} else {
			this.m = this.i = Infinity;
			this.mInv = this.iInv = 0;

			this.v = vzero;
			this.w = 0;
		}

		const space = this.space;
		if (space !== null) {
			space.assertUnlocked();

			if (oldType !== BodyType.Static) this.activate();

			const fromArray = space.arrayForBodyType(oldType);
			const toArray = space.arrayForBodyType(type);
			if (fromArray !== toArray) {
				arrayDeleteObj(fromArray, this);
				toArray.push(this);
			}

			const fromIndex = oldType === BodyType.Static ? space.staticShapes : space.dynamicShapes;
			const toIndex = type === BodyType.Static ? space.staticShapes : space.dynamicShapes;
			if (fromIndex !== toIndex) {
				for (let shape = this.shapeList; shape; shape = shape.next) {
					fromIndex.remove(shape, shape.hashid);
					toIndex.insert(shape, shape.hashid);
				}
			}
		}
	}

	/** Recomputes mass, moment and center of gravity from the attached shapes' mass info. */
	accumulateMassFromShapes(): void {
		if (this.getType() !== BodyType.Dynamic) return;

		this.m = this.i = 0;
		this.cog = vzero;

		// Cache the position to realign it at the end.
		const pos = this.getPosition();

		for (let shape = this.shapeList; shape; shape = shape.next) {
			const info = shape.massInfo;
			const m = info.m;

			if (m > 0) {
				const msum = this.m + m;

				this.i += m * info.i + vdistsq(this.cog, info.cog) * (m * this.m) / msum;
				this.cog = vlerp(this.cog, info.cog, m / msum);
				this.m = msum;
			}
		}

		this.mInv = 1 / this.m;
		this.iInv = 1 / this.i;

		// Realign the body since the CoG has probably moved.
		this.setPosition(pos);
		this.sanityCheck();
	}

	getSpace(): Space | null {
		return this.space;
	}

	getMass(): number {
		return this.m;
	}

	setMass(mass: number): void {
		assertHard(this.getType() === BodyType.Dynamic, 'You cannot set the mass of kinematic or static bodies.');
		assertHard(0 <= mass && mass < Infinity, 'Mass must be positive and finite.');

		this.activate();
		this.m = mass;
		this.mInv = mass === 0 ? Infinity : 1 / mass;
		this.sanityCheck();
	}

	getMoment(): number {
		return this.i;
	}

	setMoment(moment: number): void {
		assertHard(moment >= 0, 'Moment of Inertia must be positive.');

		this.activate();
		this.i = moment;
		this.iInv = moment === 0 ? Infinity : 1 / moment;
		this.sanityCheck();
	}

	/** The rotation vector of the body. (The x basis vector of its transform.) */
	getRotation(): Vect {
		return v(this.transform.a, this.transform.b);
	}

	addShape(shape: Shape): void {
		const next = this.shapeList;
		if (next) next.prev = shape;

		shape.next = next;
		this.shapeList = shape;

		if (shape.massInfo.m > 0) this.accumulateMassFromShapes();
	}

	removeShape(shape: Shape): void {
		const prev = shape.prev;
		const next = shape.next;

		if (prev) {
			prev.next = next;
		} else {
			this.shapeList = next;
		}

		if (next) next.prev = prev;

		shape.prev = null;
		shape.next = null;

		if (this.getType() === BodyType.Dynamic && shape.massInfo.m > 0) {
			this.accumulateMassFromShapes();
		}
	}

	removeConstraint(constraint: Constraint): void {
		this.constraintList = filterConstraints(this.constraintList, this, constraint);
	}

	/** p is the position of the center of gravity. */
	private setTransform(p: Vect, a: number): void {
		const rot = vforangle(a);
		const c = this.cog;

		this.transform = transformNewTranspose(
			rot.x, -rot.y, p.x - (c.x * rot.x - c.y * rot.y),
			rot.y, rot.x, p.y - (c.x * rot.y + c.y * rot.x),
		);
	}

	/** Position of the body's origin (not its center of gravity). */
	getPosition(): Vect {
		return transformPoint(this.transform, vzero);
	}

	setPosition(position: Vect): void {
		this.activate();
		const p = this.p = vadd(transformVect(this.transform, this.cog), position);
		this.sanityCheck();

		this.setTransform(p, this.a);
	}

	/** Offset of the center of gravity in body local coordinates. */
	getCenterOfGravity(): Vect {
		return this.cog;
	}

	setCenterOfGravity(cog: Vect): void {
		this.activate();
		this.cog = cog;
		this.sanityCheck();
	}

	getVelocity(): Vect {
		return this.v;
	}

	setVelocity(velocity: Vect): void {
		this.activate();
		this.v = velocity;
		this.sanityCheck();
	}

	/** Force applied to the body for the next time step. */
	getForce(): Vect {
		return this.f;
	}

	setForce(force: Vect): void {
		this.activate();
		this.f = force;
		this.sanityCheck();
	}

	getAngle(): number {
		return this.a;
	}

	setAngle(angle: number): void {
		this.activate();
		this.a = angle;
		this.sanityCheck();

		this.setTransform(this.p, angle);
	}

	getAngularVelocity(): number {
		return this.w;
	}

	setAngularVelocity(angularVelocity: number): void {
		this.activate();
		this.w = angularVelocity;
		this.sanityCheck();
	}

	/** Torque applied to the body for the next time step. */
	getTorque(): number {
		return this.t;
	}

	setTorque(torque: number): void {
		this.activate();
		this.t = torque;
		this.sanityCheck();
	}

	getUserData(): unknown {
		return this.userData;
	}

	setUserData(userData: unknown): void {
		this.userData = userData;
	}

	setVelocityUpdateFunc(velocityFunc: BodyVelocityFunc): void {
		this.velocityFunc = velocityFunc;
	}

	/** Not generally recommended to override unless the replacement calls updatePosition(). */
	setPositionUpdateFunc(positionFunc: BodyPositionFunc): void {
		this.positionFunc = positionFunc;
	}

	/** Default velocity integration. */
	updateVelocity(gravity: Vect, damping: number, dt: number): void {
		// Skip kinematic bodies.
		if (this.getType() === BodyType.Kinematic) return;

		assertSoft(this.m > 0 && this.i > 0, `Body's mass and moment must be positive to simulate. (Mass: ${this.m} Moment: ${this.i})`);

		this.v = vadd(vmult(this.v, damping), vmult(vadd(gravity, vmult(this.f, this.mInv)), dt));
		this.w = this.w * damping + this.t * this.iInv * dt;

		this.f = vzero;
		this.t = 0;

		this.sanityCheck();
	}

	/** Default position integration. */
	updatePosition(dt: number): void {
		const p = this.p = vadd(this.p, vmult(vadd(this.v, this.vBias), dt));
		const a = this.a = this.a + (this.w + this.wBias) * dt;
		this.sanityCheck();
		this.setTransform(p, a);

		this.vBias = vzero;
		this.wBias = 0;

		this.sanityCheck();
	}

	/** Convert body relative/local coordinates to absolute/world coordinates. */
	localToWorld(point: Vect): Vect {
		return transformPoint(this.transform, point);
	}

	/** Convert body absolute/world coordinates to relative/local coordinates. */
	worldToLocal(point: Vect): Vect {
		return transformPoint(transformRigidInverse(this.transform), point);
	}

	/** Apply a force to a body. Both the force and point are expressed in world coordinates. */
	applyForceAtWorldPoint(force: Vect, point: Vect): void {
		this.activate();
		this.f = vadd(this.f, force);

		const r = vsub(point, transformPoint(this.transform, this.cog));
		this.t += vcross(r, force);
	}

	/** Apply a force to a body. Both the force and point are expressed in body local coordinates. */
	applyForceAtLocalPoint(force: Vect, point: Vect): void {
		this.applyForceAtWorldPoint(transformVect(this.transform, force), transformPoint(this.transform, point));
	}

	/** Apply an impulse to a body. Both the impulse and point are expressed in world coordinates. */
	applyImpulseAtWorldPoint(impulse: Vect, point: Vect): void {
		this.activate();

		const r = vsub(point, transformPoint(this.transform, this.cog));
		applyImpulse(this, impulse, r);
	}

	/** Apply an impulse to a body. Both the impulse and point are expressed in body local coordinates. */
	applyImpulseAtLocalPoint(impulse: Vect, point: Vect): void {
		this.applyImpulseAtWorldPoint(transformVect(this.transform, impulse), transformPoint(this.transform, point));
	}

	/** Velocity of the body at a point on the body in local coordinates. */
	getVelocityAtLocalPoint(point: Vect): Vect {
		const r = transformVect(this.transform, vsub(point, this.cog));
		return vadd(this.v, vmult(vperp(r), this.w));
	}

	/** Velocity of the body at a point on the body in world coordinates. */
	getVelocityAtWorldPoint(point: Vect): Vect {
		const r = vsub(point, transformPoint(this.transform, this.cog));
		return vadd(this.v, vmult(vperp(r), this.w));
	}

	kineticEnergy(): number {
		// Skip the zero terms so infinite mass bodies at rest don't produce NaN.
		const vsq = vdot(this.v, this.v);
		const wsq = this.w * this.w;
		return (vsq !== 0 ? vsq * this.m : 0) + (wsq !== 0 ? wsq * this.i : 0);
	}

	/** Calls func once for each shape attached to the body. */
	eachShape(func: (shape: Shape) => void): void {
		let shape = this.shapeList;
		while (shape) {
			const next = shape.next;
			func(shape);
			shape = next;
		}
	}

	/** Calls func once for each constraint attached to the body and added to the space. */
	eachConstraint(func: (constraint: Constraint) => void): void {
		let constraint = this.constraintList;
		while (constraint) {
			const next = constraintNext(constraint, this);
			func(constraint);
			constraint = next;
		}
	}

	/**
	 * Calls func once for each arbiter currently active on the body. The arbiter's shapes and
	 * bodies are ordered so that this body comes first.
	 */
	eachArbiter(func: (arbiter: Arbiter) => void): void {
		let arb = this.arbiterList;
		while (arb) {
			const next = arbiterNext(arb, this);

			const swapped = arb.swapped;
			arb.swapped = this === arb.bodyB;
			func(arb);
			arb.swapped = swapped;

			arb = next;
		}
	}

	pushArbiter(arb: Arbiter): void {
		assertSoft(arb.threadForBody(this).next === null, 'Internal Error: Dangling contact graph pointers detected. (A)');
		assertSoft(arb.threadForBody(this).prev === null, 'Internal Error: Dangling contact graph pointers detected. (B)');

		const next = this.arbiterList;
		assertSoft(next === null || next.threadForBody(this).prev === null, 'Internal Error: Dangling contact graph pointers detected. (C)');
		arb.threadForBody(this).next = next;

		if (next) next.threadForBody(this).prev = arb;
		this.arbiterList = arb;
	}

	/** Wake up a sleeping or idle body. */
	activate(): void {
		if (this.getType() !== BodyType.Dynamic) return;

		this.sleeping.idleTime = 0;

		const root = this.sleeping.root;
		if (root && root.isSleeping()) {
			assertSoft(root.getType() === BodyType.Dynamic, 'Internal Error: Non-dynamic body component root detected.');

			const space = root.space;
			assertSoft(space !== null, 'Internal Error: Sleeping body is not in a space.');

			let body: Body | null = root;
			while (body) {
				const next: Body | null = body.sleeping.next;

				body.sleeping.idleTime = 0;
				body.sleeping.root = null;
				body.sleeping.next = null;
				space.activateBody(body);

				body = next;
			}

			arrayDeleteObj(space.sleepingComponents, root);
		}

		for (let arb = this.arbiterList; arb; arb = arbiterNext(arb, this)) {
			// Reset the idle timer of things the body is touching so they aren't left hanging in the air.
			const other = arb.bodyA === this ? arb.bodyB : arb.bodyA;
			if (other.getType() !== BodyType.Static) other.sleeping.idleTime = 0;
		}
	}

	/** Wake up any sleeping or idle bodies touching this static body, optionally only those touching filter. */
	activateStatic(filter: Shape | null): void {
		assertHard(this.getType() === BodyType.Static, 'activateStatic() called on a non-static body.');

		for (let arb = this.arbiterList; arb; arb = arbiterNext(arb, this)) {
			if (!filter || filter === arb.a || filter === arb.b) {
				(arb.bodyA === this ? arb.bodyB : arb.bodyA).activate();
			}
		}
	}

	/** Force a body to fall asleep immediately. */
	sleep(): void {
		this.sleepWithGroup(null);
	}

	/** Force a body to fall asleep immediately along with other bodies in a group. */
	sleepWithGroup(group: Body | null): void {
		assertHard(this.getType() === BodyType.Dynamic, 'Non-dynamic bodies cannot be put to sleep.');

		const space = this.space;
		assertHard(space !== null, 'The body must be added to a space before it can be put to sleep.');
		assertHard(!space.isLocked(), 'Bodies cannot be put to sleep during a query or a call to Space.step(). Put these calls into a post-step callback.');
		assertHard(space.getSleepTimeThreshold() < Infinity, 'Sleeping is not enabled on the space. You cannot sleep a body without setting a sleep time threshold on the space.');
		const groupRoot = group ? group.sleeping.root : null;
		assertHard(group === null || groupRoot !== null, 'Cannot use a non-sleeping body as a group identifier.');

		if (this.isSleeping()) {
			assertHard(this.sleeping.root === groupRoot, "The body is already sleeping and it's group cannot be reassigned.");
			return;
		}

		for (let shape = this.shapeList; shape; shape = shape.next) shape.cacheBB();
		space.deactivateBody(this);

		if (groupRoot) {
			this.sleeping.root = groupRoot;
			this.sleeping.next = groupRoot.sleeping.next;
			this.sleeping.idleTime = 0;

			groupRoot.sleeping.next = this;
		} else {
			this.sleeping.root = this;
			this.sleeping.next = null;
			this.sleeping.idleTime = 0;

			space.sleepingComponents.push(this);
		}

		arrayDeleteObj(space.dynamicBodies, this);
	}
}

function filterConstraints(node: Constraint | null, body: Body, filter: Constraint): Constraint | null {
	if (node === null) return null;
	if (node === filter) return constraintNext(node, body);

	if (node.a === body) {
		node.nextA = filterConstraints(node.nextA, body, filter);
	} else {
		node.nextB = filterConstraints(node.nextB, body, filter);
	}

	return node;
}
